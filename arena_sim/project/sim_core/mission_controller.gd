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
const MLP_SENSED_PICO2_RL_PATH := "res://data/rl_mlp_sensed_pico2_cem.json"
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
const PICO2_DT_S := 0.005
const RAD_S_TO_RPM := 60.0 / TAU
const INTAKE_LAT_TOL_BASE_IN := 0.50  # 12.7 mm
const INTAKE_YAW_TOL_BASE_DEG := 10.0
const PLUSH_MASS_KG := 0.20
const PLUSH_MU := 0.55
const DRIVE_PHASES: Array[String] = ["ENTER", "LAP", "TO_PIT", "EXIT_PIT", "PARK"]
const VALID_START_TRIGGER_MODES: Array[String] = ["flag_raise", "flag_lower", "switch_hold_5s"]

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
	"rl_mlp_sensed_pico2_policy",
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
var _rl_mlp_sensed_pico2_weights: Array[float] = []
var _rl_mlp_sensed_pico2_hidden_dim: int = 0
var _rl_mlp_sensed_pico2_meta: Dictionary = {}
var _rl_v2_weights: Array[float] = []
var _rl_v3_weights: Array[float] = []
var _loaded_catalog_sha: String = ""
var _fast_eval_mode: bool = false

static var _bundled_policy_cache: Dictionary = {}

var _ekf: EkfEstimator = EkfEstimator.new()
var _phys_ray_ekf: EkfEstimator = EkfEstimator.new()
var _cached_plush_sig: PackedFloat64Array = PackedFloat64Array()
var _cached_plush_polys_raw: Array[PackedVector2Array] = []
var _cached_plush_polys_valid: Array[PackedVector2Array] = []
var _cached_sensed_polys_ver: int = -1
var _cached_sensed_polys: Array[PackedVector2Array] = []
var _hw_active_cached: bool = false
var _hw_tof_noise_cached: float = SensorSuite.TOF_NOISE_IN
var _hw_tof_dropout_cached: float = SensorSuite.TOF_DROPOUT
var _i2c_enabled_cached: bool = false
var _i2c_period_cached: float = 0.04
var _i2c_fov_deg_cached: float = 20.0
var _i2c_sub_cnt_cached: int = 3
var _refl_enabled_cached: bool = false
var _refl_edge_jit_cached: float = 0.0
var _cached_phys_barrier_polys: Array[PackedVector2Array] = []
var _cached_cam_plush_sig: PackedFloat64Array = PackedFloat64Array()
var _cached_cam_flag_pose: Vector2 = Vector2(NAN, NAN)
var _cached_cam_plush_list: Array = []
var _cached_cam_plush_polys: Array[PackedVector2Array] = []
var _cached_cam_opts: Dictionary = {}
var _cached_score_dict: Dictionary = {}
var _cached_score_valid: bool = false
var _cached_score_green: bool = false
var _cached_score_early: bool = false
var _cached_score_entered: bool = false
var _cached_score_laps: int = -1
var _cached_score_finish: float = -2.0
var _cached_score_parked: bool = false
var _cached_score_park_ov: float = -1.0
var _cached_score_phys_exch: bool = false
var _cached_score_red_loc: String = ""
var _cached_score_blue_loc: String = ""
var _cached_score_blue_rev: bool = false
var _cached_score_exch_res: String = ""
var _cached_score_wc: Array[int] = []
var _cached_score_pwc: Array[int] = []
var _cached_score_vc: Array[int] = []
var _cached_score_flag_up: bool = false
var _cached_score_lv: int = -1
var _cached_score_human: bool = false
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
var _sim_vx_m_s: float = 0.0
var _sim_prev_vx_m_s: float = 0.0
var _sim_vy_m_s: float = 0.0
var _sim_w_rad_s: float = 0.0
var _sim_lift_m: float = 0.045
var _sim_gate_open: float = 0.0
var _sim_wheel_travel_in: Vector2 = Vector2.ZERO
var _sim_enc_counts: Vector2i = Vector2i.ZERO
var _sim_enc_accum: Vector2 = Vector2.ZERO
var _sim_last_enc_delta: Vector2 = Vector2.ZERO
var _sim_prev_duty_lr: Vector2 = Vector2.ZERO
var _sim_last_drive_forces: Dictionary = {}
var _sim_energy_mwh: float = 0.0
var _sim_thermal_delta_t_c: float = 0.0
var _sim_plush_live: Array[Dictionary] = []
var _sim_wall_contact_tick: bool = false
var _sim_pit_wall_contact_tick: bool = false
var _sim_vehicle_contact_tick: bool = false
var _sim_virtual_exchange_success: bool = true
var _sim_red_tire_pos_in: Vector2 = Vector2.ZERO
var _sim_blue_tire_pos_in: Vector2 = Vector2.ZERO
var _sim_blue_tire_source_box: int = 1
var _sim_blue_tire_in_intake: bool = false
var _last_white_bits: Array[bool] = []
var _has_prev_white: bool = false
var _refl_cand_bits: Array[bool] = []
var _refl_cand_streak: Array[int] = []
var _sensed_blue_tire_est_in: Vector2 = Vector2.ZERO
var _has_sensed_blue_tire_est: bool = false
var _blue_tire_est_observed_at_s: float = -1.0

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

var sensed_rl_enabled: bool = false
var inspector_preview_enabled: bool = false
var start_trigger_mode: String = "flag_raise"
var pico2_firmware_loop_enabled: bool = false
var _movable_plush: bool = true
var _oracle_reads_count: int = 0
var _last_cam_read: Dictionary = {}
var _last_pocket_sensor_read: Dictionary = {}
var _last_encoder_delta_step: Vector2 = Vector2.ZERO

var _i2c_tof_accum_s: float = 1.0
var _i2c_tof_fresh: bool = true
var _i2c_tof_cached_hits: Array[Dictionary] = []
var _i2c_wall_cached_sample: Array = [null, null, null, null]
var _last_tof_hits: Array[Dictionary] = []
var _last_sensed_tof_hits: Array[Dictionary] = []
var _sensed_v_in_s: float = 0.0
var _sensed_w_rad_s: float = 0.0
var _prev_sensed_v_in_s: float = 0.0
var _sensed_contact_cooldown_s: float = 0.0
var _sensed_stall_contact_s: float = 0.0
var _sensed_wall_contact_tick: bool = false
var _sensed_vehicle_contact_tick: bool = false
var _contact_ekf_cooldown_s: float = 0.0
var _ekf_range_reject_streak: int = 0
var _park_tof_confirmed: bool = false
var _park_tof_ema_front: float = -1.0
var _park_tof_ema_y: float = -1.0
var _park_tof_ema_count: int = 0
var _park_tof_confirm_streak: int = 0
var _park_stalled_box_s: float = 0.0

var _pico2_shaper_speed_m_s: float = 0.0
var _pico2_shaper_yaw_rad_s: float = 0.0
var _pico2_pi_int_l: float = 0.0
var _pico2_pi_int_r: float = 0.0
var _pico2_pi_out_l: float = 0.0
var _pico2_pi_out_r: float = 0.0
var _pico2_last_duty_l: float = 0.0
var _pico2_last_duty_r: float = 0.0
var _pico2_last_target_rpm_l: float = 0.0
var _pico2_last_target_rpm_r: float = 0.0
var _pico2_enc_accum: Vector2 = Vector2.ZERO
var _pico2_enc_counts: Vector2i = Vector2i.ZERO
var _pico2_accum_s: float = 0.0
var _pico2_carry_enc: Vector2 = Vector2.ZERO
var _pico2_tick_count: int = 0
var _pico2_prev_phase: String = ""
var _pico2_prev_rec_phase: String = ""
var _pico2_prev_exch_sub: String = ""


static func create_route_path(pts: PackedVector2Array) -> RoutePath:
	return RoutePath.new(pts)


static func compute_auto_flag_up(sim_time_s: float, trigger_mode: String, raise_s: float = 0.60) -> bool:
	if trigger_mode == "flag_lower":
		return sim_time_s < raise_s
	if trigger_mode == "switch_hold_5s":
		return false
	return sim_time_s >= raise_s


func _init() -> void:
	# Use static callable + acyclic sub-object callable so _route_planner never
	# captures a strong reference back to self (eliminates RefCounted leak cycle).
	_route_planner.set_callbacks(
		Callable(MissionController, "create_route_path"),
		Callable(_exchange_sm, "pit_corner_and_goal")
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
	_hw_active_cached = (not _hw_noise.is_empty()) and (not bool(_hw_noise.get("is_nominal", true)))
	_hw_tof_noise_cached = float(_hw_noise.get("tof_noise_in", SensorSuite.TOF_NOISE_IN)) if _hw_active_cached else SensorSuite.TOF_NOISE_IN
	_hw_tof_dropout_cached = float(_hw_noise.get("tof_dropout", SensorSuite.TOF_DROPOUT)) if _hw_active_cached else SensorSuite.TOF_DROPOUT
	var _i2c_init := HardwareNoiseProfile.get_i2c_tof_options(_hw_noise)
	_i2c_enabled_cached = bool(_i2c_init.get("enabled", false))
	_i2c_period_cached = float(_i2c_init.get("period_s", 0.04))
	_i2c_fov_deg_cached = float(_i2c_init.get("fov_cone_deg", 20.0))
	_i2c_sub_cnt_cached = maxi(1, int(_i2c_init.get("subray_count", 3)))
	var _refl_init := HardwareNoiseProfile.get_reflectance_options(_hw_noise)
	_refl_enabled_cached = bool(_refl_init.get("enabled", false))
	_refl_edge_jit_cached = float(_refl_init.get("edge_jitter_in", 0.0))
	_cached_phys_barrier_polys = _world.get_physical_barrier_polygons() if _world != null else ([] as Array[PackedVector2Array])
	_cached_cam_plush_sig.clear()
	_cached_cam_flag_pose = Vector2(NAN, NAN)
	_cached_cam_plush_list.clear()
	_cached_cam_plush_polys.clear()
	_cached_cam_opts = {
		"world": _world,
		"barrier_polys": _cached_phys_barrier_polys,
		"plush_obstacles": _cached_cam_plush_list,
		"plush_polys": _cached_cam_plush_polys,
		"camera_occlusion_enabled": true,
		"occlusion_enabled": true,
		"w_rad_s": 0.0,
		"rng": _sensor_rng,
		"blue_tire_pos_in": Vector2.ZERO,
		"apply_blue_tire_noise": _sensor_noise_enabled or _hw_active_cached,
		"include_plush_targets": false,
	}
	_cached_score_valid = false
	_cached_score_dict.clear()
	var exch_sim := bool(options.get("exchange_success", true))
	_sim_virtual_exchange_success = exch_sim
	sensed_rl_enabled = bool(options.get("sensed_rl_enabled", sensed_rl_enabled))
	inspector_preview_enabled = bool(options.get("inspector_preview_enabled", inspector_preview_enabled))
	pico2_firmware_loop_enabled = bool(options.get("pico2_firmware_loop_enabled", pico2_firmware_loop_enabled))
	_fast_eval_mode = bool(options.get("fast_eval_mode", false))
	_movable_plush = bool(options.get("movable_plush", true))
	var req_trig := str(options.get("start_trigger_mode", start_trigger_mode)).strip_edges().to_lower()
	if req_trig in VALID_START_TRIGGER_MODES:
		start_trigger_mode = req_trig

	var start_c := Vector2(19.479, 39.0)
	if _world != null and _world.start_box_in.has("center_in"):
		start_c = _world.start_box_in["center_in"]
	_sim_pose_in = Vector3(start_c.x, start_c.y, 0.0)
	_prev_pose_in = _sim_pose_in
	_sim_v_in_s = 0.0
	_sim_vx_m_s = 0.0
	_sim_prev_vx_m_s = 0.0
	_sim_vy_m_s = 0.0
	_sim_w_rad_s = 0.0
	_sim_wheel_travel_in = Vector2.ZERO
	_sim_enc_counts = Vector2i.ZERO
	_sim_enc_accum = Vector2.ZERO
	_sim_last_enc_delta = Vector2.ZERO
	_sim_prev_duty_lr = Vector2.ZERO
	_sim_last_drive_forces.clear()
	_sim_energy_mwh = 0.0
	_sim_thermal_delta_t_c = 0.0
	_sim_wall_contact_tick = false
	_sim_pit_wall_contact_tick = false
	_sim_vehicle_contact_tick = false
	_sim_plush_live.clear()
	if _layout_val != null:
		for po in _layout_val.get_plush_obstacles():
			var pd := po.duplicate(true)
			pd["vx_m_s"] = 0.0
			pd["vy_m_s"] = 0.0
			pd["w_rad_s"] = 0.0
			_sim_plush_live.append(pd)
	_last_white_bits = []
	_has_prev_white = false
	_refl_cand_bits = []
	_refl_cand_streak = []
	_sensed_blue_tire_est_in = Vector2.ZERO
	_has_sensed_blue_tire_est = false
	_blue_tire_est_observed_at_s = -1.0
	_oracle_reads_count = 0
	_last_cam_read.clear()
	_last_pocket_sensor_read.clear()
	_last_encoder_delta_step = Vector2.ZERO
	_i2c_tof_accum_s = 1.0
	_i2c_tof_fresh = true
	_i2c_tof_cached_hits.clear()
	_i2c_wall_cached_sample = [null, null, null, null]
	_last_tof_hits.clear()
	_last_sensed_tof_hits.clear()
	_sensed_v_in_s = 0.0
	_sensed_w_rad_s = 0.0
	_prev_sensed_v_in_s = 0.0
	_sensed_contact_cooldown_s = 0.0
	_sensed_stall_contact_s = 0.0
	_sensed_wall_contact_tick = false
	_sensed_vehicle_contact_tick = false
	_contact_ekf_cooldown_s = 0.0
	_ekf_range_reject_streak = 0
	_park_tof_confirmed = false
	_park_tof_ema_front = -1.0
	_park_tof_ema_y = -1.0
	_park_tof_ema_count = 0
	_park_tof_confirm_streak = 0
	_park_stalled_box_s = 0.0
	_pico2_shaper_speed_m_s = 0.0
	_pico2_shaper_yaw_rad_s = 0.0
	_cached_plush_sig.clear()
	_cached_plush_polys_raw.clear()
	_cached_plush_polys_valid.clear()
	_cached_sensed_polys_ver = -1
	_cached_sensed_polys.clear()
	_phys_ray_ekf.init_pose(Vector3.ZERO)
	_pico2_pi_int_l = 0.0
	_pico2_pi_int_r = 0.0
	_pico2_pi_out_l = 0.0
	_pico2_pi_out_r = 0.0
	_pico2_last_duty_l = 0.0
	_pico2_last_duty_r = 0.0
	_pico2_last_target_rpm_l = 0.0
	_pico2_last_target_rpm_r = 0.0
	_pico2_enc_accum = Vector2.ZERO
	_pico2_enc_counts = Vector2i.ZERO
	_pico2_accum_s = 0.0
	_pico2_carry_enc = Vector2.ZERO
	_pico2_tick_count = 0
	_pico2_prev_phase = ""
	_pico2_prev_rec_phase = ""
	_pico2_prev_exch_sub = ""

	if _ekf == null:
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
	var est_center_mode := _contact_aware_lanes_val
	var v_min_hits := 2 if prec_mode else 3
	if _vmap == null:
		_vmap = SensorSuite.VehicleMap.new(v_min_hits, v_cluster, v_len, v_wid, SensorSuite.CENTRE_Y_IN, est_center_mode)
	else:
		_vmap.min_hits = maxi(1, v_min_hits)
		_vmap.cluster_in = maxf(0.1, v_cluster)
		_vmap.guide_length_in = maxf(0.1, v_len)
		_vmap.guide_width_in = maxf(0.1, v_wid)
		_vmap.centre_y_in = SensorSuite.CENTRE_Y_IN
		_vmap.estimate_center = est_center_mode
		_vmap.clear()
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
	_resolved_box_val = 2 if _is_zero_oracle_active() else (_world.assigned_box if _world != null else 1)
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
		"oracle_free": _is_zero_oracle_active(),
		"contact_aware_lanes": _contact_aware_lanes_val,
		"pit_align_entry": _pit_align_entry_val,
		"physical_exchange": _physical_exchange_val,
		"attempt_exchange": _attempt_exchange,
		"resolved_box": _resolved_box_val,
		"pico2_loop": pico2_firmware_loop_enabled,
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
		"pico2_loop": pico2_firmware_loop_enabled,
		"cruise_in_s": _cruise_in_s,
		"v_max_in_s": _v_max_in_s,
		"w_max_rad_s": _w_max_rad_s,
		"a_max_in_s2": _a_max_in_s2,
	})
	_exchange_sm.reset_state(start_c)
	_sim_lift_m = 0.045 if _exchange_sm.red_tire_carried else 0.0
	_sim_gate_open = 0.0
	_sim_red_tire_pos_in = start_c
	var true_blue_box_id := _world.assigned_box if _world != null else _resolved_box_val
	var blue_box := _world.get_pit_box(true_blue_box_id) if _world != null else {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0, "center_in": Vector2(7.0, 9.0)}
	var blue_box_c: Vector2 = blue_box.get("center_in", Vector2(7.0, 9.0))
	var blue_off := _world.get_physical_blue_tire_offset_in() if _world != null else Vector2.ZERO
	_sim_blue_tire_pos_in = Vector2(float(blue_box["x0"]) + 4.5, blue_box_c.y - 2.0) + blue_off
	_sim_blue_tire_source_box = true_blue_box_id
	_sim_blue_tire_in_intake = false

	_watchdog.reset(_sim_pose_in, _t)

	_route_planner.last_ekf_cov_xy_trace = _ekf.get_covariance_xy_trace() if _is_zero_oracle_active() else 0.0
	_build_routes()
	_telemetry_log.reset(_sim_pose_in, preset_id, _route_planner.lap_length_in)


static func _is_rl_mode(mode_name: String) -> bool:
	return mode_name in [
		"rl_single_plush_policy",
		"rl_compact_8_5_policy",
		"rl_mlp_sensed_pico2_policy",
		"rl_v2_policy",
		"rl_v3_primary_policy",
		"custom_rl_policy",
	]


func _is_zero_oracle_active() -> bool:
	return controller_mode == "sensed_recovery" or (sensed_rl_enabled and _is_rl_mode(controller_mode))


func set_sensed_rl_enabled(enabled: bool) -> void:
	sensed_rl_enabled = enabled
	if _route_planner != null and "oracle_free" in _route_planner:
		_route_planner.oracle_free = _is_zero_oracle_active()


func set_inspector_preview_enabled(enabled: bool) -> void:
	inspector_preview_enabled = enabled


func set_pico2_firmware_loop_enabled(enabled: bool) -> void:
	if enabled != pico2_firmware_loop_enabled:
		_reset_pico2_loop_state()
	pico2_firmware_loop_enabled = enabled
	if _route_planner != null:
		_route_planner.pico2_loop = enabled
	if _exchange_sm != null:
		_exchange_sm.pico2_loop = enabled


func _reset_pico2_loop_state() -> void:
	_pico2_shaper_speed_m_s = 0.0
	_pico2_shaper_yaw_rad_s = 0.0
	_pico2_pi_int_l = 0.0
	_pico2_pi_int_r = 0.0
	_pico2_pi_out_l = 0.0
	_pico2_pi_out_r = 0.0
	_pico2_last_duty_l = 0.0
	_pico2_last_duty_r = 0.0
	_pico2_last_target_rpm_l = 0.0
	_pico2_last_target_rpm_r = 0.0
	_pico2_carry_enc = Vector2.ZERO
	_pico2_accum_s = 0.0
	_pico2_enc_accum = Vector2.ZERO
	_pico2_enc_counts = Vector2i.ZERO
	_pico2_tick_count = 0
	_pico2_prev_phase = ""
	_pico2_prev_rec_phase = ""
	_pico2_prev_exch_sub = ""


func set_start_trigger_mode(mode: String) -> bool:
	var clean := mode.strip_edges().to_lower()
	if not (clean in VALID_START_TRIGGER_MODES):
		return false
	start_trigger_mode = clean
	return true


func get_zero_oracle_audit() -> Dictionary:
	var active := _is_zero_oracle_active()
	var pipeline := "oracle_pose_plus_layout"
	if controller_mode == "sensed_recovery":
		pipeline = "ekf_tof_cam"
	elif active:
		pipeline = "sensed_rl_ekf_tof"
	var out := _TelemetryLog.build_zero_oracle_audit(
		controller_mode,
		_route_planner,
		_exchange_sm,
		_watchdog,
		pipeline,
		sensed_rl_enabled and _is_rl_mode(controller_mode),
		_oracle_reads_count
	)
	out["ekf_cov_xy_trace"] = snappedf(_ekf.get_covariance_xy_trace(), 0.0001)
	return out


func get_diagnostics() -> Dictionary:
	return {
		"phase": _phase,
		"stop_reason": _stop_reason,
		"controller_mode": controller_mode,
		"sensed_rl_enabled": sensed_rl_enabled,
		"start_trigger_mode": start_trigger_mode,
		"pico2_firmware_loop_enabled": pico2_firmware_loop_enabled,
		"zero_oracle_audit": get_zero_oracle_audit(),
		"ekf_pose_in": _ekf.get_pose_in(),
		"ekf_cov_xy_trace": _ekf.get_covariance_xy_trace(),
		"energy_mwh": snappedf(_sim_energy_mwh, 0.001),
		"thermal_delta_t_c": snappedf(_sim_thermal_delta_t_c, 0.01),
		"exchange_result": _exchange_result,
		"laps": _laps,
		"score_breakdown": compute_score(),
	}


func evaluate_intake_alignment(pose_in: Vector3, tire_pos_in: Vector2) -> Dictionary:
	var local_pt := SensorSuite.to_local(pose_in, tire_pos_in)
	var intake_w_mm := _cfg.intake_width_mm if _cfg != null else 126.0
	var mech_id := _cfg.mechanism_id if _cfg != null else "fork_and_54mm_gate"
	var has_pickup := _cfg.has_pickup if _cfg != null else true
	var pit_fixture_on := _world.pit_fixture_enabled if _world != null else true
	var tire_mass_g := _world.tire_mass_g if _world != null else 78.0
	var tire_ground_mu := _world.tire_ground_mu if _world != null else 0.65
	var bare_floor_capable := (mech_id == "beveled_wedge_roller_scoop" or mech_id == "bore_mandrel_fork")
	var bare_floor_blocked := (not pit_fixture_on) and (not bare_floor_capable)

	var width_scale := clampf(intake_w_mm / 126.0, 0.85, 1.35) if intake_w_mm > 0.0 else 1.0
	var mass_scale := 1.0
	var mu_scale := 1.0
	if not pit_fixture_on:
		if mech_id == "beveled_wedge_roller_scoop":
			# Bare-floor wedge needs tire-ground friction to climb onto the 10 deg ramp rather than snowplowing
			mu_scale = clampf(tire_ground_mu / 0.55, 0.65, 1.12)
			mass_scale = clampf(1.0 - maxf(0.0, tire_mass_g - 85.0) / 260.0, 0.72, 1.04)
		elif mech_id == "bore_mandrel_fork":
			# Overhead mandrel drops directly into Ø40.30 mm bore: insensitive to floor friction, mildly sensitive to heavy mass
			mu_scale = 1.0
			mass_scale = clampf(1.0 - maxf(0.0, tire_mass_g - 100.0) / 320.0, 0.80, 1.02)
	elif tire_mass_g > 95.0 or tire_ground_mu < 0.50:
		mass_scale = clampf(1.0 - maxf(0.0, tire_mass_g - 95.0) / 360.0, 0.82, 1.0)
		mu_scale = clampf(tire_ground_mu / 0.50, 0.82, 1.0)

	var lat_tol_in := INTAKE_LAT_TOL_BASE_IN * width_scale * mu_scale * mass_scale
	var yaw_tol_deg := INTAKE_YAW_TOL_BASE_DEG * width_scale * mu_scale * mass_scale
	var target_bearing := atan2(tire_pos_in.y - pose_in.y, tire_pos_in.x - pose_in.x)
	var yaw_err_deg := rad_to_deg(absf(SensorSuite.wrap_angle(target_bearing - pose_in.z)))
	var pocket_off_in := FORK_POCKET_OFFSET_IN if _cfg == null else minf(FORK_POCKET_OFFSET_IN, maxf(1.97, 0.5 * _cfg.chassis_length_in - 1.732))
	var seated := false
	var aligned := false
	if mech_id == "bore_mandrel_fork" and not pit_fixture_on:
		var radial_err_in := Vector2(local_pt.x - pocket_off_in, local_pt.y).length()
		var bore_tol_in := 0.65 * mass_scale
		seated = radial_err_in <= bore_tol_in
		aligned = has_pickup and (not bare_floor_blocked) and seated and yaw_err_deg <= maxf(yaw_tol_deg, 14.0)
	else:
		seated = local_pt.x >= 0.0 and local_pt.x <= pocket_off_in + 0.45
		aligned = has_pickup and (not bare_floor_blocked) and seated and absf(local_pt.y) <= lat_tol_in and yaw_err_deg <= yaw_tol_deg
	return {
		"aligned": aligned,
		"seated": seated,
		"lat_err_in": absf(local_pt.y),
		"lat_tol_in": lat_tol_in,
		"yaw_err_deg": yaw_err_deg,
		"yaw_tol_deg": yaw_tol_deg,
		"local_pt": local_pt,
		"pit_fixture_enabled": pit_fixture_on,
		"bare_floor_capable": bare_floor_capable,
		"bare_floor_blocked": bare_floor_blocked,
		"tire_mass_g": tire_mass_g,
		"tire_ground_mu": tire_ground_mu,
		"mu_scale": mu_scale,
		"mass_scale": mass_scale,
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
		var use_ekf := _is_zero_oracle_active()
		obs = build_observation({
			"pose_in": _ekf.get_pose_in() if use_ekf else _sim_pose_in,
			"v_in_s": _sensed_v_in_s if use_ekf else _sim_v_in_s,
			"w_rad_s": _sensed_w_rad_s if use_ekf else _sim_w_rad_s,
			"use_ekf_obs": use_ekf,
		})
	var is_rl := _is_rl_mode(controller_mode)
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
		elif controller_mode == "rl_mlp_sensed_pico2_policy":
			arch = "mlp"
			hdim = _rl_mlp_sensed_pico2_hidden_dim
			pid = str(_rl_mlp_sensed_pico2_meta.get("policy_id", "rl_mlp_sensed_pico2_cem"))
		elif controller_mode == "rl_v2_policy":
			arch = "linear"
			pid = "rl_v2"
		elif controller_mode == "rl_v3_primary_policy":
			arch = "linear"
			pid = "rl_v3_primary"

	var top_v: Array[Dictionary] = []
	var top_w: Array[Dictionary] = []
	var hidden_acts: Array[float] = []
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
	elif is_rl and arch == "mlp" and hdim >= MLP_HIDDEN_MIN and weights.size() == hdim * (OBS_LEN + 3) + 2:
		var w1_len := hdim * OBS_LEN
		var b1_off := w1_len
		var w2_off := b1_off + hdim
		var b2_off := w2_off + 2 * hdim
		var z_v := float(weights[b2_off])
		var z_w := float(weights[b2_off + 1])
		var h_vals: Array[float] = []
		h_vals.resize(hdim)
		for j in range(hdim):
			var acc := float(weights[b1_off + j])
			var row := j * OBS_LEN
			for i in range(OBS_LEN):
				acc += float(weights[row + i]) * float(obs[i])
			var hj := tanh(acc)
			h_vals[j] = hj
			hidden_acts.append(snappedf(hj, 0.001))
			z_v += float(weights[w2_off + j]) * hj
			z_w += float(weights[w2_off + hdim + j]) * hj
		var a_v := tanh(z_v)
		var a_w := tanh(z_w)
		var out_deriv_v := 1.0 - a_v * a_v
		var out_deriv_w := 1.0 - a_w * a_w
		var v_items_m: Array[Dictionary] = []
		var w_items_m: Array[Dictionary] = []
		for i in range(OBS_LEN):
			var sum_v := 0.0
			var sum_w := 0.0
			for j in range(hdim):
				var hj := h_vals[j]
				var dh := 1.0 - hj * hj
				var w1_ji := float(weights[j * OBS_LEN + i])
				sum_v += float(weights[w2_off + j]) * dh * w1_ji
				sum_w += float(weights[w2_off + hdim + j]) * dh * w1_ji
			var c_v_m := out_deriv_v * sum_v * float(obs[i])
			var c_w_m := out_deriv_w * sum_w * float(obs[i])
			v_items_m.append({"idx": i, "label": OBS_LABELS[i], "contrib": snappedf(c_v_m, 0.001), "abs_c": absf(c_v_m)})
			w_items_m.append({"idx": i, "label": OBS_LABELS[i], "contrib": snappedf(c_w_m, 0.001), "abs_c": absf(c_w_m)})
		v_items_m.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return float(a["abs_c"]) > float(b["abs_c"]))
		w_items_m.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return float(a["abs_c"]) > float(b["abs_c"]))
		for k in range(3):
			top_v.append({"idx": int(v_items_m[k]["idx"]), "label": str(v_items_m[k]["label"]), "contrib": float(v_items_m[k]["contrib"])})
			top_w.append({"idx": int(w_items_m[k]["idx"]), "label": str(w_items_m[k]["label"]), "contrib": float(w_items_m[k]["contrib"])})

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
		"hidden_activations": hidden_acts,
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
	var zero_oracle := _is_zero_oracle_active()
	var plush_obstacles: Array = _sim_plush_live if (not using_external_pose and not _sim_plush_live.is_empty()) else (_layout.get_plush_obstacles() if _layout != null else [])
	if using_external_pose and state.has("plush_obstacles_live") and (state["plush_obstacles_live"] is Array):
		plush_obstacles = state["plush_obstacles_live"]
	var cam_read := {}
	var tof_hits: Array[Dictionary] = []
	var cmd := {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": cur_lift_m, "gate_target_open": cur_gate_open}
	var ekf_pose := _ekf.get_pose_in()
	_last_obs_vec.clear()

	# Update 25 Hz realistic I2C ToF sample-and-hold cadence if enabled
	if _i2c_enabled_cached:
		if step_dt > 0.0:
			_i2c_tof_accum_s += step_dt
		if _i2c_tof_accum_s >= _i2c_period_cached - 1e-6 or _i2c_tof_cached_hits.is_empty():
			_i2c_tof_fresh = true
			_i2c_tof_accum_s = fmod(_i2c_tof_accum_s, _i2c_period_cached) if step_dt > 0.0 else 0.0
		else:
			_i2c_tof_fresh = false
	else:
		_i2c_tof_fresh = true

	var watchdog_active := (
		(controller_mode in ["classical", "sensed_recovery"])
		or (_is_rl_mode(controller_mode) and sensed_rl_enabled)
		or (pit_align_entry and (_phase in ["TO_PIT", "PARK"]) and (_pit_stage in ["to_corner", "align", "enter"]))
	)
	var sensed_replan_active := (controller_mode == "sensed_recovery") or (_is_rl_mode(controller_mode) and sensed_rl_enabled)

	if using_external_pose:
		cam_read = _sample_camera(cur_pose, state, true, plush_obstacles, cur_w_rad_s)
		_last_cam_read = cam_read
		tof_hits = _sample_tof(cur_pose, plush_obstacles)
		_last_tof_hits = tof_hits
		if step_dt > 0.0:
			_run_ekf_step(state, cur_pose, cur_v_in_s, cur_w_rad_s, tof_hits, plush_obstacles, step_dt, false)
		ekf_pose = _ekf.get_pose_in()
		if zero_oracle:
			if _i2c_tof_fresh or _phase == "PARK":
				_last_sensed_tof_hits = _project_tof_hits_for_ekf(tof_hits, ekf_pose)
			else:
				_last_sensed_tof_hits.clear()
		if _i2c_tof_fresh:
			var vmap_hits := _last_sensed_tof_hits if zero_oracle else tof_hits
			if contact_aware_lanes and zero_oracle:
				if _vmap.prune_ray_cleared(vmap_hits, 6, ekf_pose) > 0:
					_route_planner.replanned_vehicle_count = mini(_route_planner.replanned_vehicle_count, maxi(0, _vmap.vehicles().size() - 1))
			var vmap_cov_tr := _ekf.get_covariance_xy_trace() if zero_oracle else 0.0
			_vmap.add(vmap_hits, ekf_pose, _t, vmap_cov_tr)
		var ctrl_pose := ekf_pose if zero_oracle else cur_pose
		var ctrl_v_in_s := _sensed_v_in_s if zero_oracle else cur_v_in_s
		var ctrl_w_rad_s := _sensed_w_rad_s if zero_oracle else cur_w_rad_s
		_apply_post_motion(state, prev_pose, cur_pose, ctrl_pose, cur_lift_m, cur_gate_open, cam_read, plush_obstacles, step_dt)
		if (contact_aware_lanes or pit_align_entry) and _phase == "EXIT_PIT" and _route_planner.should_dynamic_replan_pit(_phase, ctrl_pose, _vmap._version, _t):
			var exit_obs: Array = _vmap.vehicles() if zero_oracle else ((state.get("plush_obstacles_live", plush_obstacles) as Array) if (state.get("plush_obstacles_live", plush_obstacles) is Array) else [])
			_rebuild_exit_pit_route_for_live_obstacles(ctrl_pose, exit_obs)
			_route_planner.exit_pit_replanned = true
			_route_planner.last_pit_replan_t = _t
			_route_planner.last_pit_replan_vmap_ver = _vmap._version
		elif (contact_aware_lanes or pit_align_entry) and (_phase in ["TO_PIT", "PARK"]) and _route_planner.should_dynamic_replan_pit(_phase, ctrl_pose, _vmap._version, _t):
			var pit_obs: Array = _vmap.vehicles() if zero_oracle else ((state.get("plush_obstacles_live", plush_obstacles) as Array) if (state.get("plush_obstacles_live", plush_obstacles) is Array) else [])
			_rebuild_to_pit_route_for_live_obstacles(_phase, ctrl_pose, pit_obs)
			_route_planner.to_pit_replanned = true
			_route_planner.last_pit_replan_t = _t
			_route_planner.last_pit_replan_vmap_ver = _vmap._version
		if sensed_replan_active and _phase == "LAP":
			_maybe_replan_sensed(ctrl_pose)
		elif sensed_replan_active and _phase == "ENTER":
			_maybe_replan_sensed_cw_enter(ctrl_pose)
		cmd = _compute_command(state, ctrl_pose, ctrl_v_in_s, ctrl_w_rad_s, cur_lift_m, cur_gate_open, step_dt)
		if step_dt > 0.0 and watchdog_active and (_phase in DRIVE_PHASES):
			var prev_rec := _recovery_phase
			_update_stall_watchdog(state, ctrl_pose, cmd, step_dt)
			if _phase in ["DONE", "STOPPED"]:
				cmd["v_cmd"] = 0.0
				cmd["w_cmd"] = 0.0
			elif _recovery_phase != prev_rec:
				cmd = _compute_command(state, ctrl_pose, ctrl_v_in_s, ctrl_w_rad_s, cur_lift_m, cur_gate_open, step_dt)
		else:
			_watchdog.reset_anchors(ctrl_pose, _t)
		if pico2_firmware_loop_enabled and step_dt > 0.0 and not (_phase in ["DONE", "STOPPED", "WAIT_START", "SWITCH_HOLD"]):
			var phase_switched := (_phase != _pico2_prev_phase) and not (_pico2_prev_phase == "ENTER" and _phase == "LAP")
			var rec_switched := (_recovery_phase != _pico2_prev_rec_phase)
			var exch_switched := (_phase == "EXCHANGE" and _exchange_subphase != _pico2_prev_exch_sub)
			if phase_switched or rec_switched or exch_switched:
				_reset_pico2_loop_state()
			_pico2_prev_phase = _phase
			_pico2_prev_rec_phase = _recovery_phase
			_pico2_prev_exch_sub = _exchange_subphase if _phase == "EXCHANGE" else ""
			var enc_for_pico2: Variant = state.get("encoder_delta", _last_encoder_delta_step) if (state.has("encoder_delta") and (state["encoder_delta"] is Vector2)) else null
			var shaped := _step_pico2_firmware_loop(float(cmd["v_cmd"]), float(cmd["w_cmd"]), cur_v_in_s * RobotConfig.IN_TO_M, cur_w_rad_s, step_dt, enc_for_pico2)
			cmd["v_cmd"] = float(shaped.x)
			cmd["w_cmd"] = float(shaped.y)
	else:
		_check_human_contact(state, prev_pose)
		var ctrl_pose_pre := ekf_pose if zero_oracle else prev_pose
		if sensed_replan_active and _phase == "LAP":
			_maybe_replan_sensed(ctrl_pose_pre)
		elif sensed_replan_active and _phase == "ENTER":
			_maybe_replan_sensed_cw_enter(ctrl_pose_pre)
		if pico2_firmware_loop_enabled and step_dt > 0.0 and not (_phase in ["DONE", "STOPPED"]):
			var phase_switched := (_phase != _pico2_prev_phase) and not (_pico2_prev_phase == "ENTER" and _phase == "LAP")
			var rec_switched := (_recovery_phase != _pico2_prev_rec_phase)
			var exch_switched := (_phase == "EXCHANGE" and _exchange_subphase != _pico2_prev_exch_sub)
			if phase_switched or rec_switched or exch_switched:
				_reset_pico2_loop_state()
			_pico2_prev_phase = _phase
			_pico2_prev_rec_phase = _recovery_phase
			_pico2_prev_exch_sub = _exchange_subphase if _phase == "EXCHANGE" else ""
		cmd = _compute_command(state, ctrl_pose_pre, _sensed_v_in_s if zero_oracle else cur_v_in_s, _sensed_w_rad_s if zero_oracle else cur_w_rad_s, cur_lift_m, cur_gate_open, step_dt)

		if step_dt > 0.0 and not (_phase in ["DONE", "STOPPED"]):
			_step_internal_kinematics(float(cmd["v_cmd"]), float(cmd["w_cmd"]), float(cmd["lift_target_m"]), float(cmd["gate_target_open"]), step_dt)

		cur_pose = _sim_pose_in
		cur_v_in_s = _sim_v_in_s
		cur_w_rad_s = _sim_w_rad_s
		cur_lift_m = _sim_lift_m
		cur_gate_open = _sim_gate_open
		if not _sim_plush_live.is_empty():
			plush_obstacles = _sim_plush_live

		var need_cam := (not _fast_eval_mode) or zero_oracle or (_phase in ["WAIT_START", "ENTER"]) or (_phase == "LAP" and _laps < 2)
		if need_cam:
			cam_read = _sample_camera(cur_pose, state, true, plush_obstacles, cur_w_rad_s)
			_last_cam_read = cam_read
		if (not _fast_eval_mode) or zero_oracle:
			tof_hits = _sample_tof(cur_pose, plush_obstacles)
			_last_tof_hits = tof_hits
			if step_dt > 0.0:
				_run_ekf_step(state, cur_pose, cur_v_in_s, cur_w_rad_s, tof_hits, plush_obstacles, step_dt, true)
			ekf_pose = _ekf.get_pose_in()
			if zero_oracle:
				if _i2c_tof_fresh or _phase == "PARK":
					_last_sensed_tof_hits = _project_tof_hits_for_ekf(tof_hits, ekf_pose)
				else:
					_last_sensed_tof_hits.clear()
			if _i2c_tof_fresh:
				var vmap_hits_i := _last_sensed_tof_hits if zero_oracle else tof_hits
				if contact_aware_lanes and zero_oracle:
					if _vmap.prune_ray_cleared(vmap_hits_i, 6, ekf_pose) > 0:
						_route_planner.replanned_vehicle_count = mini(_route_planner.replanned_vehicle_count, maxi(0, _vmap.vehicles().size() - 1))
				var vmap_cov_tr_i := _ekf.get_covariance_xy_trace() if zero_oracle else 0.0
				_vmap.add(vmap_hits_i, ekf_pose, _t, vmap_cov_tr_i)
		var ctrl_pose_post := ekf_pose if zero_oracle else cur_pose
		_apply_post_motion(state, prev_pose, cur_pose, ctrl_pose_post, cur_lift_m, cur_gate_open, cam_read, plush_obstacles, step_dt)
		if (contact_aware_lanes or pit_align_entry) and _phase == "EXIT_PIT" and _route_planner.should_dynamic_replan_pit(_phase, ctrl_pose_post, _vmap._version, _t):
			var exit_obs_int: Array = _vmap.vehicles() if zero_oracle else plush_obstacles
			_rebuild_exit_pit_route_for_live_obstacles(ctrl_pose_post, exit_obs_int)
			_route_planner.exit_pit_replanned = true
			_route_planner.last_pit_replan_t = _t
			_route_planner.last_pit_replan_vmap_ver = _vmap._version
		elif (contact_aware_lanes or pit_align_entry) and (_phase in ["TO_PIT", "PARK"]) and _route_planner.should_dynamic_replan_pit(_phase, ctrl_pose_post, _vmap._version, _t):
			var pit_obs_int: Array = _vmap.vehicles() if zero_oracle else plush_obstacles
			_rebuild_to_pit_route_for_live_obstacles(_phase, ctrl_pose_post, pit_obs_int)
			_route_planner.to_pit_replanned = true
			_route_planner.last_pit_replan_t = _t
			_route_planner.last_pit_replan_vmap_ver = _vmap._version
		if step_dt > 0.0 and watchdog_active and (_phase in DRIVE_PHASES):
			_update_stall_watchdog(state, ctrl_pose_post, cmd, step_dt)
		else:
			_watchdog.reset_anchors(ctrl_pose_post, _t)
		if _phase in ["DONE", "STOPPED"]:
			cmd["v_cmd"] = 0.0
			cmd["w_cmd"] = 0.0

	var sensed_vehicles: Array[Dictionary] = _vmap.vehicles() if (not _fast_eval_mode or zero_oracle) else ([] as Array[Dictionary])
	_prev_pose_in = cur_pose
	_last_v_cmd = float(cmd["v_cmd"])
	_last_w_cmd = float(cmd["w_cmd"])
	if _is_rl_mode(controller_mode) or inspector_preview_enabled:
		if _last_obs_vec.size() != OBS_LEN:
			_last_obs_vec = build_observation({
				"pose_in": ekf_pose if zero_oracle else cur_pose,
				"v_in_s": _sensed_v_in_s if zero_oracle else cur_v_in_s,
				"w_rad_s": _sensed_w_rad_s if zero_oracle else cur_w_rad_s,
				"use_ekf_obs": zero_oracle,
			})
	if not _fast_eval_mode:
		_telemetry_log.record_mission_log_tick(
			step_dt, prev_phase_step, prev_laps_step, _phase, _laps, _exchange_result,
			_t, _odometry_m, _last_white_bits, _sim_w_rad_s, ekf_pose, _band_rings, cur_pose, cam_read, state,
			_cfg_chassis_length_in(), _cfg_chassis_width_in(), _cfg_chassis_shape()
		)
	var ekf_errs: Dictionary = {} if _fast_eval_mode else _ekf.get_errors(cur_pose, false)
	var planned_pts := PackedVector2Array()
	if not _fast_eval_mode and not _route_name.is_empty() and _routes.has(_route_name):
		planned_pts = (_routes[_route_name] as RoutePath).pts
	var clearance_margins_payload: Dictionary = {} if _fast_eval_mode else get_clearance_margins()
	var zero_oracle_audit_payload: Dictionary = {} if _fast_eval_mode else get_zero_oracle_audit()
	var plush_obstacles_live_payload: Array = [] if _fast_eval_mode else (_sim_plush_live.duplicate(true) if not using_external_pose else plush_obstacles)

	return {
		"diag_suppressed": _fast_eval_mode,
		"v_cmd": float(cmd["v_cmd"]),
		"w_cmd": float(cmd["w_cmd"]),
		"lift_target_m": float(cmd["lift_target_m"]),
		"gate_target_open": float(cmd["gate_target_open"]),
		"phase": _phase,
		"exchange_subphase": _exchange_subphase,
		"score_breakdown": compute_score(),
		"events": {} if _fast_eval_mode else _events.duplicate(true),
		"events_count": 0 if _fast_eval_mode else _events.size(),
		"events_live_count": _events.size(),
		"planned_path_in": planned_pts,
		"ekf_pose_in": ekf_pose,
		"ekf_cov_xy_trace": _ekf.get_covariance_xy_trace(),
		"ekf_errors": ekf_errs,
		"tof_hits": tof_hits,
		"tof_hits_count": tof_hits.size(),
		"sensed_vehicles": sensed_vehicles,
		"sensed_vehicles_count": sensed_vehicles.size(),
		"camera_read": cam_read,
		"human_abort": _human_abort,
		"stop_reason": _stop_reason,
		"stall_recoveries": _stall_recoveries,
		"recovery_phase": _recovery_phase,
		"line_violations": _line_violations,
		"laps": _laps,
		"assigned_box": _resolved_box,
		"box_source": _box_source,
		"pose_in": cur_pose,
		"odometry_m": _odometry_m,
		"band_crossings": [] if _fast_eval_mode else _band_crossings.duplicate(true),
		"band_crossings_count": 0 if _fast_eval_mode else _band_crossings.size(),
		"band_crossings_live_count": _band_crossings.size(),
		"clearance_margins": {} if _fast_eval_mode else clearance_margins_payload,
		"clearance_margins_count": clearance_margins_payload.size(),
		"zero_oracle_audit": {} if _fast_eval_mode else zero_oracle_audit_payload,
		"zero_oracle_audit_count": zero_oracle_audit_payload.size(),
		"plush_obstacles_live": plush_obstacles_live_payload,
		"plush_obstacles_live_count": plush_obstacles_live_payload.size(),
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
		var h_discs := _layout.get_human_discs()
		if not h_discs.is_empty():
			var robot_poly := _get_robot_footprint(pose_in)
			for h in h_discs:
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


func _sample_camera(
	pose_in: Vector3,
	state: Dictionary,
	record_votes: bool,
	plush_obstacles: Array = [],
	cur_w_rad_s: float = 0.0
) -> Dictionary:
	var tag_pose := _world.get_physical_tag_pose_in() if _world != null else (_layout.get_tag_pose_in() if _layout != null else Vector2(28.0, 39.0))
	var flag_pose := _world.get_physical_flag_pose_in() if _world != null else (_layout.get_flag_pose_in() if _layout != null else Vector2(30.0, 39.0))
	var true_box := _world.assigned_box if _world != null else 1
	var flag_input_up := bool(state.get("flag_up", _t > 0.6))
	var eff_plush: Array = plush_obstacles
	if eff_plush.is_empty() and _layout != null:
		eff_plush = _layout.get_plush_obstacles()
	var cached_raw: Array[PackedVector2Array] = _get_cached_plush_polys_pair(eff_plush)["raw"]
	var cam_cache_hit := (
		not _cached_plush_sig.is_empty()
		and _cached_plush_sig == _cached_cam_plush_sig
		and _cached_cam_flag_pose == flag_pose
	)
	var eff_plush_cam: Array
	var eff_plush_polys: Array[PackedVector2Array]
	if cam_cache_hit:
		eff_plush_cam = _cached_cam_plush_list
		eff_plush_polys = _cached_cam_plush_polys
	else:
		eff_plush_cam = []
		eff_plush_polys = []
		for idx_p in range(eff_plush.size()):
			var po: Variant = eff_plush[idx_p]
			if po is Dictionary:
				var p_poly: PackedVector2Array = cached_raw[idx_p] if idx_p < cached_raw.size() else SensorSuite.obstacle_to_polygon(po as Dictionary)
				if p_poly.size() >= 3 and SensorSuite.circle_polygon_distance(flag_pose.x, flag_pose.y, 0.1, p_poly) < 0.0:
					continue
				eff_plush_cam.append(po)
				if p_poly.size() >= 3:
					eff_plush_polys.append(p_poly)
		if not _cached_plush_sig.is_empty():
			_cached_cam_plush_sig = _cached_plush_sig.duplicate()
			_cached_cam_flag_pose = flag_pose
			_cached_cam_plush_list = eff_plush_cam
			_cached_cam_plush_polys = eff_plush_polys
	var phys_blue_pos := _sim_blue_tire_pos_in
	if state.has("blue_tire_pos_in") and (state["blue_tire_pos_in"] is Vector2):
		phys_blue_pos = state["blue_tire_pos_in"] as Vector2
	_cached_cam_opts["world"] = _world
	_cached_cam_opts["barrier_polys"] = _cached_phys_barrier_polys
	_cached_cam_opts["plush_obstacles"] = eff_plush_cam
	_cached_cam_opts["plush_polys"] = eff_plush_polys
	_cached_cam_opts["w_rad_s"] = cur_w_rad_s
	_cached_cam_opts["rng"] = _sensor_rng
	_cached_cam_opts["blue_tire_pos_in"] = phys_blue_pos
	_cached_cam_opts["apply_blue_tire_noise"] = _sensor_noise_enabled or _hw_active_cached
	var cam_fwd_in := _active_camera_forward_in()
	var cam_read := SensorSuite.read_camera(
		pose_in,
		tag_pose,
		true_box,
		flag_pose,
		flag_input_up,
		cam_fwd_in,
		SensorSuite.CAMERA_FOV_RAD,
		SensorSuite.CAMERA_MAX_RANGE_IN,
		_cached_cam_opts
	)
	if bool(cam_read.get("blue_tire_visible", false)) and not _blue_tire_carried:
		var nav_cam_pose := _ekf.get_pose_in() if (_is_zero_oracle_active() and _ekf != null) else pose_in
		var nav_cam_orig := SensorSuite.to_world(nav_cam_pose, Vector2(cam_fwd_in, 0.0))
		var est_ang := nav_cam_pose.z + float(cam_read.get("blue_tire_bearing_rad", 0.0))
		var est_rng := float(cam_read.get("blue_tire_range_in", -1.0))
		if est_rng > 0.0:
			var est_pt := nav_cam_orig + Vector2(cos(est_ang), sin(est_ang)) * est_rng
			var box_chk := _world.get_pit_box(_resolved_box) if _world != null else {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0}
			if (
				est_pt.x >= float(box_chk.get("x0", 1.0)) - 2.0
				and est_pt.x <= float(box_chk.get("x1", 13.0)) + 2.0
				and est_pt.y >= float(box_chk.get("y0", 3.0)) - 2.0
				and est_pt.y <= float(box_chk.get("y1", 15.0)) + 2.0
			):
				_blue_tire_est_observed_at_s = _t
				if _has_sensed_blue_tire_est:
					var pit_locked_cam := (_phase == "EXCHANGE" and est_rng <= 16.5 and absf(cos(nav_cam_pose.z)) >= 0.85 and nav_cam_pose.x <= 16.8)
					var alpha_bt := 0.90 if pit_locked_cam else (0.65 if (_phase == "EXCHANGE" and est_rng <= 18.0) else 0.35)
					_sensed_blue_tire_est_in = _sensed_blue_tire_est_in.lerp(est_pt, alpha_bt)
				else:
					_sensed_blue_tire_est_in = est_pt
					_has_sensed_blue_tire_est = true
	if _has_sensed_blue_tire_est and not _blue_tire_carried:
		cam_read["blue_tire_est_in"] = _sensed_blue_tire_est_in
		cam_read["blue_tire_est_observed_at_s"] = _blue_tire_est_observed_at_s
	if record_votes and _box_source != "tag" and bool(cam_read.get("tag_visible", false)) and _phase in ["WAIT_START", "SWITCH_HOLD", "ENTER", "LAP", "TO_PIT", "EXIT_PIT", "PARK"]:
		var tid := int(cam_read.get("tag_id", 0))
		if tid >= 1 and tid <= 3:
			_tag_votes[tid] = int(_tag_votes.get(tid, 0)) + 1
	return cam_read


func _cfg_chassis_length_in() -> float:
	return _cfg.chassis_length_in if _cfg != null else 10.0


func _cfg_chassis_width_in() -> float:
	return _cfg.chassis_width_in if _cfg != null else 10.0


func _cfg_chassis_shape() -> String:
	return _cfg.chassis_shape if _cfg != null else "square"


func _active_camera_forward_in() -> float:
	return SensorSuite.get_camera_forward_in(_cfg_chassis_length_in())


func _active_tof_rays(suite_id: String) -> Array[Dictionary]:
	return SensorSuite.get_tof_rays(suite_id, _cfg_chassis_length_in(), _cfg_chassis_width_in(), _cfg_chassis_shape())


func _active_ekf_wall_rays() -> Array[Dictionary]:
	return SensorSuite.get_ekf_wall_rays(_cfg_chassis_length_in(), _cfg_chassis_width_in(), _cfg_chassis_shape())


func _active_reflectance_offsets() -> Array[Vector2]:
	return SensorSuite.get_reflectance_offsets(_cfg_chassis_length_in(), _cfg_chassis_width_in(), _cfg_chassis_shape())


func _sample_pocket_sensor(state: Dictionary) -> Dictionary:
	if _cfg == null or not _cfg.has_pocket_sensor or not _cfg.has_pickup:
		_last_pocket_sensor_read = {"enabled": false, "detected": false, "range_mm": -1.0, "seated": false}
		return _last_pocket_sensor_read
	var detected := bool(state.get("pocket_sensor_detected", false))
	var range_mm := float(state.get("pocket_sensor_range_mm", -1.0))
	var seated := bool(state.get("pocket_sensor_seated", false))
	if detected and (_sensor_noise_enabled or _hw_active_cached):
		var drop_p := SensorSuite.POCKET_SENSOR_DROPOUT * (2.0 if _hw_active_cached else 1.0)
		if _sensor_rng.randf() < drop_p:
			detected = false
			range_mm = -1.0
			seated = false
		else:
			var sig_mm := SensorSuite.POCKET_SENSOR_NOISE_MM * (1.25 if _hw_active_cached else 1.0)
			range_mm = clampf(range_mm + _sensor_rng.randfn(0.0, sig_mm), 0.0, SensorSuite.POCKET_SENSOR_MAX_RANGE_MM)
			seated = range_mm <= SensorSuite.POCKET_SENSOR_SEATED_MM
	_last_pocket_sensor_read = {
		"enabled": true,
		"detected": detected,
		"range_mm": range_mm,
		"seated": seated,
	}
	return _last_pocket_sensor_read


func _sample_tof(pose_in: Vector3, plush_obstacles: Array) -> Array[Dictionary]:
	var suite_id := _cfg.sensor_suite_id if _cfg != null else "tof_5ray_plus_cam"
	var hw_active := _hw_active_cached
	if _i2c_enabled_cached:
		if not _i2c_tof_fresh and not _i2c_tof_cached_hits.is_empty():
			return _i2c_tof_cached_hits
		var eff_noise := _hw_tof_noise_cached if hw_active else (SensorSuite.TOF_NOISE_IN if _sensor_noise_enabled else 0.0)
		var eff_drop := _hw_tof_dropout_cached if hw_active else (SensorSuite.TOF_DROPOUT if _sensor_noise_enabled else 0.0)
		var cone_rng := _sensor_rng if (hw_active or _sensor_noise_enabled) else null
		_i2c_tof_cached_hits = _scan_tof_cone(pose_in, plush_obstacles, suite_id, cone_rng, eff_noise, eff_drop, _i2c_fov_deg_cached, _i2c_sub_cnt_cached)
		return _i2c_tof_cached_hits
	var obs_polys_tof: Array[PackedVector2Array] = _get_cached_plush_polys_pair(plush_obstacles)["valid"]
	var cl := _cfg_chassis_length_in()
	var cw := _cfg_chassis_width_in()
	var cs := _cfg_chassis_shape()
	if hw_active:
		var hw_noise := _hw_tof_noise_cached
		var hw_gate := maxf(SensorSuite.VEHICLE_GATE_IN, 2.85 * hw_noise)
		return SensorSuite.scan_tof(
			pose_in,
			_world,
			plush_obstacles,
			suite_id,
			_sensor_rng,
			hw_noise,
			_hw_tof_dropout_cached,
			SensorSuite.MAX_RANGE_IN,
			hw_gate,
			obs_polys_tof,
			true,
			cl,
			cw,
			cs
		)
	var scan_rng := _sensor_rng if _sensor_noise_enabled else null
	return SensorSuite.scan_tof(pose_in, _world, plush_obstacles, suite_id, scan_rng, -1.0, -1.0, SensorSuite.MAX_RANGE_IN, SensorSuite.VEHICLE_GATE_IN, obs_polys_tof, true, cl, cw, cs)


func _scan_tof_cone(
	pose_in: Vector3,
	plush_obstacles: Array,
	suite_id: String,
	rng: RandomNumberGenerator,
	eff_noise: float,
	eff_dropout: float,
	fov_cone_deg: float,
	subray_count: int
) -> Array[Dictionary]:
	var rays := _active_tof_rays(suite_id)
	var results: Array[Dictionary] = []
	if rays.is_empty():
		return results
	var g02_differs := (_world != null and _world.g02_tolerance_in > 0.0)
	var phys_barriers_ro: Array = _world.get_physical_barriers_readonly() if (_world != null and g02_differs) else []
	var obs_polys: Array[PackedVector2Array] = _get_cached_plush_polys_pair(plush_obstacles)["valid"]
	var has_obs := not obs_polys.is_empty()
	var half_cone := deg_to_rad(0.5 * fov_cone_deg)
	var pose_c := cos(pose_in.z)
	var pose_s := sin(pose_in.z)
	for r in rays:
		var idx := int(r["index"])
		var local_origin := Vector2(float(r["forward_in"]), float(r["lateral_in"]))
		var angle_local := float(r["angle_rad"])
		var origin := Vector2(
			pose_in.x + local_origin.x * pose_c - local_origin.y * pose_s,
			pose_in.y + local_origin.x * pose_s + local_origin.y * pose_c
		)
		var angle_world := pose_in.z + angle_local
		if rng != null and eff_dropout > 0.0 and rng.randf() < eff_dropout:
			results.append({
				"ray": idx,
				"origin_local_in": local_origin,
				"angle_local_rad": angle_local,
				"origin_world_in": origin,
				"range_in": -1.0,
				"expected_in": -1.0,
				"world_xy": origin,
				"is_vehicle": false,
				"dropped": true,
			})
			continue
		var eff_gate := maxf(SensorSuite.VEHICLE_GATE_IN, 2.85 * eff_noise)
		var min_d := INF
		var min_exp := INF
		for si in range(subray_count):
			var frac := 0.0 if subray_count == 1 else (-1.0 + 2.0 * float(si) / float(subray_count - 1))
			var sub_ang := angle_world + frac * half_cone
			var se := _ekf._ray_cast_barriers_fast(origin, sub_ang, _world.barriers_in, SensorSuite.MAX_RANGE_IN + eff_gate + 0.5, _world.barriers_version) if _world != null else -1.0
			if se >= 0.0 and se < min_exp:
				min_exp = se
			var d_wall := _phys_ray_ekf._ray_cast_barriers_fast(origin, sub_ang, phys_barriers_ro, SensorSuite.MAX_RANGE_IN, _world.barriers_version) if (_world != null and g02_differs) else (se if se <= SensorSuite.MAX_RANGE_IN else -1.0)
			var sd := d_wall
			if has_obs:
				var obs_lim := d_wall if d_wall >= 0.0 else SensorSuite.MAX_RANGE_IN
				var d_obs := SensorSuite.ray_cast_polygons(origin, sub_ang, obs_polys, obs_lim)
				if d_obs >= 0.0 and (sd < 0.0 or d_obs < sd):
					sd = d_obs
			if sd >= 0.0 and sd < min_d:
				min_d = sd
		var d := -1.0 if is_inf(min_d) else min_d
		var expected := -1.0 if is_inf(min_exp) else min_exp
		if d < 0.0:
			results.append({
				"ray": idx,
				"origin_local_in": local_origin,
				"angle_local_rad": angle_local,
				"origin_world_in": origin,
				"range_in": -1.0,
				"expected_in": -1.0 if (expected < 0.0 or expected > SensorSuite.MAX_RANGE_IN) else snappedf(expected, 0.001),
				"world_xy": origin,
				"is_vehicle": false,
				"dropped": true,
			})
			continue
		var measured := d
		if rng != null and eff_noise > 0.0:
			measured = maxf(0.0, d + rng.randfn(0.0, eff_noise))
		var world_hit := Vector2(origin.x + measured * cos(angle_world), origin.y + measured * sin(angle_world))
		var exp_out := -1.0 if (expected < 0.0 or expected > SensorSuite.MAX_RANGE_IN) else snappedf(expected, 0.001)
		results.append({
			"ray": idx,
			"origin_local_in": local_origin,
			"angle_local_rad": angle_local,
			"origin_world_in": origin,
			"range_in": snappedf(measured, 0.001),
			"expected_in": exp_out,
			"world_xy": world_hit,
			"is_vehicle": SensorSuite.classify_tof_hit(measured, expected, eff_gate),
			"dropped": false,
		})
	return results


func _project_tof_hits_for_ekf(tof_hits: Array[Dictionary], nav_pose: Vector3) -> Array[Dictionary]:
	# Zero-oracle ToF projection: uses ONLY raw range_in / dropped / sensor mounting geometry
	# together with nav_pose (EKF) and nominal _world.barriers_in. Never reads true-pose
	# world_xy, origin_world_in, expected_in, or is_vehicle from tof_hits.
	var out: Array[Dictionary] = []
	if tof_hits.is_empty():
		return out
	var hw_active := _hw_active_cached
	var eff_noise := _hw_tof_noise_cached if hw_active else (SensorSuite.TOF_NOISE_IN if _sensor_noise_enabled else 0.0)
	var cov_tr := _ekf.get_covariance_xy_trace() if _ekf != null else 0.0
	var cov_gate_pad := minf(1.5, 0.5 * sqrt(maxf(0.0, cov_tr - 1.0))) if cov_tr > 1.0 else 0.0
	var eff_gate := maxf(SensorSuite.VEHICLE_GATE_IN, 2.85 * eff_noise) + cov_gate_pad
	var i2c_on := _i2c_enabled_cached
	var half_cone := deg_to_rad(0.5 * _i2c_fov_deg_cached)
	var sub_cnt := _i2c_sub_cnt_cached if i2c_on else 1
	var max_exp_range := (SensorSuite.MAX_RANGE_IN + eff_gate + 0.5) if i2c_on else SensorSuite.MAX_RANGE_IN
	var c := cos(nav_pose.z)
	var s := sin(nav_pose.z)
	for h in tof_hits:
		var local_origin: Vector2 = h.get("origin_local_in", Vector2.ZERO)
		var angle_local := float(h.get("angle_local_rad", 0.0))
		var orig := Vector2(
			nav_pose.x + local_origin.x * c - local_origin.y * s,
			nav_pose.y + local_origin.x * s + local_origin.y * c
		)
		var ang_w := nav_pose.z + angle_local
		var dropped := bool(h.get("dropped", false))
		var r := float(h.get("range_in", -1.0))
		if dropped or r < 0.0:
			out.append({
				"ray": int(h.get("ray", 0)),
				"origin_local_in": local_origin,
				"angle_local_rad": angle_local,
				"origin_world_in": orig,
				"range_in": -1.0,
				"expected_in": -1.0,
				"world_xy": orig,
				"is_vehicle": false,
				"dropped": true,
			})
			continue
		var expected := -1.0
		if _world != null:
			if i2c_on and sub_cnt > 1:
				var min_exp := INF
				for si in range(sub_cnt):
					var frac := -1.0 + 2.0 * float(si) / float(sub_cnt - 1)
					var se := _ekf._ray_cast_barriers_fast(orig, ang_w + frac * half_cone, _world.barriers_in, max_exp_range, _world.barriers_version)
					if se >= 0.0 and se < min_exp:
						min_exp = se
				expected = -1.0 if is_inf(min_exp) else min_exp
			else:
				expected = _ekf._ray_cast_barriers_fast(orig, ang_w, _world.barriers_in, max_exp_range, _world.barriers_version)
		var world_hit := Vector2(orig.x + r * cos(ang_w), orig.y + r * sin(ang_w))
		var exp_out := -1.0 if (expected < 0.0 or expected > SensorSuite.MAX_RANGE_IN) else snappedf(expected, 0.001)
		out.append({
			"ray": int(h.get("ray", 0)),
			"origin_local_in": local_origin,
			"angle_local_rad": angle_local,
			"origin_world_in": orig,
			"range_in": r,
			"expected_in": exp_out,
			"world_xy": world_hit,
			"is_vehicle": SensorSuite.classify_tof_hit(r, expected, eff_gate),
			"dropped": false,
		})
	return out


func _compute_zero_oracle_contact_proxy(
	sensed_hits: Array[Dictionary],
	raw_enc_v: float,
	dt: float
) -> Vector2i:
	# Pure onboard contact proxy for zero-oracle mode: uses ONLY encoder velocity,
	# previous drive commands, EKF-projected ToF ranges, and mapped VehicleMap clusters.
	# Returns Vector2i(wall_contact_proxy, vehicle_contact_proxy).
	var cmd_driving := not (_phase in ["WAIT_START", "SWITCH_HOLD", "EXCHANGE", "DONE", "STOPPED"]) and (
		absf(_last_v_cmd) >= 0.15 or absf(_last_w_cmd) >= 0.35
	)
	var speed_deficit := cmd_driving and absf(_last_v_cmd) >= 0.22 and (
		absf(_sensed_v_in_s) < 1.5 or (raw_enc_v * signf(_last_v_cmd) < -1.0)
	)
	var decel_spike := cmd_driving and absf(_last_v_cmd) >= 0.18 and ((_sensed_v_in_s - _prev_sensed_v_in_s) * signf(_last_v_cmd) < -3.5)
	if speed_deficit:
		_sensed_stall_contact_s += dt
	else:
		_sensed_stall_contact_s = maxf(0.0, _sensed_stall_contact_s - 2.0 * dt)

	var min_veh_r := INF
	var min_wall_r := INF
	for h in sensed_hits:
		if bool(h.get("dropped", false)):
			continue
		var r := float(h.get("range_in", -1.0))
		if r < 0.0:
			continue
		if bool(h.get("is_vehicle", false)):
			min_veh_r = minf(min_veh_r, r)
		else:
			min_wall_r = minf(min_wall_r, r)
	for wt in _mlog_last_wall_tof:
		if wt != null and (wt is float or wt is int):
			var wtv := float(wt)
			if is_finite(wtv) and wtv >= 0.0:
				min_wall_r = minf(min_wall_r, wtv)

	var near_vmap := false
	if _vmap != null and not _vmap.clusters.is_empty():
		var ep := _ekf.get_pose_in()
		var ep2 := Vector2(ep.x, ep.y)
		for c in _vmap.clusters:
			if int(c.get("count", 0)) >= _vmap.min_hits:
				if ep2.distance_to(Vector2(float(c["cx"]), float(c["cy"]))) <= 6.2:
					near_vmap = true
					break

	var veh_proxy := (min_veh_r <= 1.25) or (near_vmap and (decel_spike or _sensed_stall_contact_s >= 0.05))
	var wall_proxy := (not veh_proxy) and (
		(min_wall_r <= 0.85 and (decel_spike or _sensed_stall_contact_s >= 0.05))
		or _sensed_stall_contact_s >= 0.08
	)
	_sensed_wall_contact_tick = wall_proxy
	_sensed_vehicle_contact_tick = veh_proxy
	if veh_proxy:
		_sensed_contact_cooldown_s = 1.5
	else:
		_sensed_contact_cooldown_s = maxf(0.0, _sensed_contact_cooldown_s - dt)
	return Vector2i(1 if wall_proxy else 0, 1 if veh_proxy else 0)


func _compute_zero_oracle_contact_proxy_fast(
	tof_hits: Array[Dictionary],
	nav_pose: Vector3,
	raw_enc_v: float,
	dt: float
) -> Vector2i:
	# Bit-identical zero-allocation version of _compute_zero_oracle_contact_proxy:
	# Only classifies rays with range_in <= 1.25 in (larger ranges cannot trigger either
	# min_veh_r <= 1.25 or min_wall_r <= 0.85).
	var cmd_driving := not (_phase in ["WAIT_START", "SWITCH_HOLD", "EXCHANGE", "DONE", "STOPPED"]) and (
		absf(_last_v_cmd) >= 0.15 or absf(_last_w_cmd) >= 0.35
	)
	var speed_deficit := cmd_driving and absf(_last_v_cmd) >= 0.22 and (
		absf(_sensed_v_in_s) < 1.5 or (raw_enc_v * signf(_last_v_cmd) < -1.0)
	)
	var decel_spike := cmd_driving and absf(_last_v_cmd) >= 0.18 and ((_sensed_v_in_s - _prev_sensed_v_in_s) * signf(_last_v_cmd) < -3.5)
	if speed_deficit:
		_sensed_stall_contact_s += dt
	else:
		_sensed_stall_contact_s = maxf(0.0, _sensed_stall_contact_s - 2.0 * dt)

	var min_veh_r := INF
	var min_wall_r := INF
	if not tof_hits.is_empty():
		var have_close := false
		for h in tof_hits:
			if bool(h.get("dropped", false)):
				continue
			var r_chk := float(h.get("range_in", -1.0))
			if r_chk >= 0.0 and r_chk <= 1.25:
				have_close = true
				break
		if have_close:
			var hw_active := _hw_active_cached
			var eff_noise := _hw_tof_noise_cached if hw_active else (SensorSuite.TOF_NOISE_IN if _sensor_noise_enabled else 0.0)
			var cov_tr := _ekf.get_covariance_xy_trace() if _ekf != null else 0.0
			var cov_gate_pad := minf(1.5, 0.5 * sqrt(maxf(0.0, cov_tr - 1.0))) if cov_tr > 1.0 else 0.0
			var eff_gate := maxf(SensorSuite.VEHICLE_GATE_IN, 2.85 * eff_noise) + cov_gate_pad
			var i2c_on := _i2c_enabled_cached
			var half_cone := deg_to_rad(0.5 * _i2c_fov_deg_cached)
			var sub_cnt := _i2c_sub_cnt_cached if i2c_on else 1
			var max_exp_range := (SensorSuite.MAX_RANGE_IN + eff_gate + 0.5) if i2c_on else SensorSuite.MAX_RANGE_IN
			var c := cos(nav_pose.z)
			var s := sin(nav_pose.z)
			for h in tof_hits:
				if bool(h.get("dropped", false)):
					continue
				var r := float(h.get("range_in", -1.0))
				if r < 0.0 or r > 1.25:
					continue
				var local_origin: Vector2 = h.get("origin_local_in", Vector2.ZERO)
				var angle_local := float(h.get("angle_local_rad", 0.0))
				var orig := Vector2(nav_pose.x + local_origin.x * c - local_origin.y * s, nav_pose.y + local_origin.x * s + local_origin.y * c)
				var ang_w := nav_pose.z + angle_local
				var expected := -1.0
				if _world != null:
					if i2c_on and sub_cnt > 1:
						var min_exp := INF
						for si in range(sub_cnt):
							var frac := -1.0 + 2.0 * float(si) / float(sub_cnt - 1)
							var se := _ekf._ray_cast_barriers_fast(orig, ang_w + frac * half_cone, _world.barriers_in, max_exp_range, _world.barriers_version)
							if se >= 0.0 and se < min_exp:
								min_exp = se
						expected = -1.0 if is_inf(min_exp) else min_exp
					else:
						expected = _ekf._ray_cast_barriers_fast(orig, ang_w, _world.barriers_in, max_exp_range, _world.barriers_version)
				if SensorSuite.classify_tof_hit(r, expected, eff_gate):
					min_veh_r = minf(min_veh_r, r)
				else:
					min_wall_r = minf(min_wall_r, r)
	for wt in _mlog_last_wall_tof:
		if wt != null and (wt is float or wt is int):
			var wtv := float(wt)
			if is_finite(wtv) and wtv >= 0.0:
				min_wall_r = minf(min_wall_r, wtv)

	var near_vmap := false
	if _vmap != null and not _vmap.clusters.is_empty():
		var ep := _ekf.get_pose_in()
		var ep2 := Vector2(ep.x, ep.y)
		for cl in _vmap.clusters:
			if int(cl.get("count", 0)) >= _vmap.min_hits:
				if ep2.distance_to(Vector2(float(cl["cx"]), float(cl["cy"]))) <= 6.2:
					near_vmap = true
					break

	var veh_proxy := (min_veh_r <= 1.25) or (near_vmap and (decel_spike or _sensed_stall_contact_s >= 0.05))
	var wall_proxy := (not veh_proxy) and (
		(min_wall_r <= 0.85 and (decel_spike or _sensed_stall_contact_s >= 0.05))
		or _sensed_stall_contact_s >= 0.08
	)
	_sensed_wall_contact_tick = wall_proxy
	_sensed_vehicle_contact_tick = veh_proxy
	if veh_proxy:
		_sensed_contact_cooldown_s = 1.5
	else:
		_sensed_contact_cooldown_s = maxf(0.0, _sensed_contact_cooldown_s - dt)
	return Vector2i(1 if wall_proxy else 0, 1 if veh_proxy else 0)


func _run_ekf_step(
	state: Dictionary,
	pose_in: Vector3,
	v_in_s: float,
	w_rad_s: float,
	tof_hits: Array[Dictionary],
	plush_obstacles: Array,
	dt: float,
	use_internal_enc: bool = false
) -> void:
	var enc_delta := Vector2.ZERO
	if state.has("encoder_delta") and (state["encoder_delta"] is Vector2):
		enc_delta = state["encoder_delta"]
	elif use_internal_enc:
		enc_delta = _sim_last_enc_delta
	else:
		enc_delta = _compute_encoder_delta(v_in_s, w_rad_s, dt)
	_last_encoder_delta_step = enc_delta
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

	# Derive zero-oracle encoder/gyro velocity estimates from onboard measurements
	var per_count_in := TAU * _ekf.wheel_radius_in / float(maxi(1, _ekf.counts_per_rev))
	var raw_enc_v := (0.5 * (enc_delta.x + enc_delta.y) * per_count_in / dt) if dt > 1e-6 else 0.0
	var raw_gyro_w := gyro_val - _ekf.get_gyro_bias_rad_s()
	_prev_sensed_v_in_s = _sensed_v_in_s
	_sensed_v_in_s = lerpf(_sensed_v_in_s, raw_enc_v, clampf(dt / 0.04, 0.15, 1.0))
	_sensed_w_rad_s = lerpf(_sensed_w_rad_s, raw_gyro_w, clampf(dt / 0.03, 0.25, 1.0))

	var wall_col := false
	var veh_col := false
	if _is_zero_oracle_active():
		var cproxy := _compute_zero_oracle_contact_proxy_fast(tof_hits, _ekf.get_pose_in(), raw_enc_v, dt)
		wall_col = cproxy.x != 0
		veh_col = cproxy.y != 0
	else:
		wall_col = bool(state.get("wall_contact", false)) if state.has("wall_contact") else _sim_wall_contact_tick
		veh_col = bool(state.get("vehicle_contact", false)) if state.has("vehicle_contact") else _sim_vehicle_contact_tick
	var active_contact := wall_col or veh_col
	if active_contact:
		_contact_ekf_cooldown_s = 0.25
		_ekf.inflate_contact_uncertainty(dt)
	else:
		_contact_ekf_cooldown_s = maxf(0.0, _contact_ekf_cooldown_s - dt)
	if enc_delta == Vector2.ZERO:
		_ekf.update_stillness(gyro_val)
	_update_ekf_lines(pose_in, dt, active_contact, _contact_ekf_cooldown_s > 0.0)
	_update_ekf_ranges(pose_in, tof_hits, plush_obstacles, active_contact, veh_col, _contact_ekf_cooldown_s > 0.0)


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
		var need_contacts := (not state.has("wall_contact")) or (not state.has("vehicle_contact"))
		var is_round_body := _cfg != null and _cfg.chassis_shape == "round"
		var robot_poly := PackedVector2Array()
		if (need_contacts or not _fast_eval_mode) and not is_round_body:
			robot_poly = _get_robot_footprint(cur_pose)
		_record_wall_and_vehicle_contacts(state, robot_poly, plush_obstacles, cur_pose)
		if not _fast_eval_mode:
			_update_clearance_margins(robot_poly, plush_obstacles, cur_pose)

	_update_physical_tires(state, cur_pose, dt)

	if not (_phase in ["DONE", "STOPPED"]):
		_route_planner.advance_route_for_pose(nav_pose)
		_update_supervisor_and_exchange(state, nav_pose, cur_pose, cur_lift_m, cur_gate_open, cam_read, dt)


func build_observation(state: Dictionary) -> Array[float]:
	var use_ekf := bool(state.get("use_ekf_obs", false))
	var zero_oracle := _is_zero_oracle_active()
	var pose_in: Vector3 = _ekf.get_pose_in() if (use_ekf or (sensed_rl_enabled and _is_rl_mode(controller_mode) and not state.has("pose_in"))) else (state.get("pose_in", _sim_pose_in) as Vector3)
	var v_in_s := _sensed_v_in_s if (use_ekf or zero_oracle) else _sim_v_in_s
	if state.has("v_in_s") and _is_finite_number(state["v_in_s"]):
		v_in_s = float(state["v_in_s"])
	elif state.has("v_m_s") and _is_finite_number(state["v_m_s"]):
		v_in_s = float(state["v_m_s"]) * RobotConfig.M_TO_IN
	var w_rad_s := float(state.get("w_rad_s", _sensed_w_rad_s if (use_ekf or zero_oracle) else _sim_w_rad_s))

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
	var obstacles: Array = _vmap.vehicles() if (use_ekf or zero_oracle) else (_layout.get_plush_obstacles() if _layout != null else [])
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
		1.0 if ((_sensed_contact_cooldown_s if (use_ekf or zero_oracle) else _contact_cooldown_s) > 0.0) else 0.0,
	]
	return obs


func compute_score() -> Dictionary:
	var red_loc := _exchange_sm.red_drop_location
	var blue_loc := _exchange_sm.blue_source_location
	if (
		_cached_score_valid
		and _cached_score_green == _green_start
		and _cached_score_early == _early_start
		and _cached_score_entered == _entered
		and _cached_score_laps == _laps
		and _cached_score_finish == _finish_s
		and _cached_score_parked == _parked
		and _cached_score_park_ov == _park_overlap_frac
		and _cached_score_phys_exch == physical_exchange
		and _cached_score_red_loc == red_loc
		and _cached_score_blue_loc == blue_loc
		and _cached_score_blue_rev == _blue_revoked
		and _cached_score_exch_res == _exchange_result
		and _cached_score_wc == _wall_contacts
		and _cached_score_pwc == _pit_wall_contacts
		and _cached_score_vc == _vehicle_contacts
		and _cached_score_flag_up == _flag_servo_up
		and _cached_score_lv == _line_violations
		and _cached_score_human == _human_abort
	):
		return _cached_score_dict if _fast_eval_mode else _cached_score_dict.duplicate(true)
	_cached_score_dict = _telemetry_log.compute_score({
		"green_start": _green_start,
		"early_start": _early_start,
		"entered": _entered,
		"laps": _laps,
		"finish_s": _finish_s,
		"parked": _parked,
		"park_overlap_frac": _park_overlap_frac,
		"physical_exchange": physical_exchange,
		"red_drop_location": red_loc,
		"blue_source_location": blue_loc,
		"blue_revoked": _blue_revoked,
		"exchange_result": _exchange_result,
		"wall_contacts": _wall_contacts,
		"pit_wall_contacts": _pit_wall_contacts,
		"vehicle_contacts": _vehicle_contacts,
		"flag_servo_up": _flag_servo_up,
		"line_violations": _line_violations,
		"human_abort": _human_abort,
	})
	_cached_score_valid = true
	_cached_score_green = _green_start
	_cached_score_early = _early_start
	_cached_score_entered = _entered
	_cached_score_laps = _laps
	_cached_score_finish = _finish_s
	_cached_score_parked = _parked
	_cached_score_park_ov = _park_overlap_frac
	_cached_score_phys_exch = physical_exchange
	_cached_score_red_loc = red_loc
	_cached_score_blue_loc = blue_loc
	_cached_score_blue_rev = _blue_revoked
	_cached_score_exch_res = _exchange_result
	_cached_score_wc = _wall_contacts.duplicate()
	_cached_score_pwc = _pit_wall_contacts.duplicate()
	_cached_score_vc = _vehicle_contacts.duplicate()
	_cached_score_flag_up = _flag_servo_up
	_cached_score_lv = _line_violations
	_cached_score_human = _human_abort
	return _cached_score_dict if _fast_eval_mode else _cached_score_dict.duplicate(true)


static func evaluate_gm2_v3_score(params: Dictionary) -> Dictionary:
	return _TelemetryLog.evaluate_gm2_v3_score(params)


func _load_catalog_policies() -> void:
	var cat_sha := _catalog.get_catalog_sha256() if (_catalog != null and _catalog.is_valid()) else ""
	if not _loaded_catalog_sha.is_empty() and _loaded_catalog_sha == cat_sha and not _rl_v3_weights.is_empty():
		return
	_rl_single_plush_weights.clear()
	_rl_single_plush_meta.clear()
	_rl_compact_8_5_weights.clear()
	_rl_compact_8_5_meta.clear()
	_rl_mlp_sensed_pico2_weights.clear()
	_rl_mlp_sensed_pico2_hidden_dim = 0
	_rl_mlp_sensed_pico2_meta.clear()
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
	var mlp_loaded := _load_bundled_mlp_policy(MLP_SENSED_PICO2_RL_PATH, "rl_mlp_sensed_pico2_cem", "Colab L4 Curriculum MLP-6 (Sensed + Pico 2 + G02)")
	if not mlp_loaded.is_empty():
		_rl_mlp_sensed_pico2_weights = mlp_loaded["weights"]
		_rl_mlp_sensed_pico2_hidden_dim = int(mlp_loaded.get("hidden_dim", 0))
		_rl_mlp_sensed_pico2_meta = mlp_loaded["meta"]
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
	_loaded_catalog_sha = cat_sha


func get_bundled_rl_summary() -> Dictionary:
	return {
		"rl_single_plush": _rl_single_plush_meta.duplicate(true),
		"rl_compact_8_5": _rl_compact_8_5_meta.duplicate(true),
		"rl_mlp_sensed_pico2": _rl_mlp_sensed_pico2_meta.duplicate(true),
		"legacy_2d_jolt_oracle": {
			"rl_v2": {"done": 0, "n": 5, "mean_score": 10.0, "note": "stalls pre-flag WAIT_START in 120 Hz Jolt oracle due to reverse-spin/transfer delta"},
			"rl_v3_primary": {"done": 0, "n": 5, "mean_score": 10.0, "note": "stalls pre-flag WAIT_START in 120 Hz Jolt oracle due to reverse-spin/transfer delta"},
		},
	}


static func _load_bundled_mlp_policy(path: String, fallback_id: String, fallback_label: String) -> Dictionary:
	if _bundled_policy_cache.has(path):
		return _bundled_policy_cache[path] as Dictionary
	if not FileAccess.file_exists(path):
		return {}
	var raw_txt := FileAccess.get_file_as_string(path)
	var parsed: Variant = JSON.parse_string(raw_txt)
	if not (parsed is Dictionary):
		return {}
	var d := parsed as Dictionary
	if str(d.get("schema", "")) != RL_POLICY_V2_SCHEMA or str(d.get("arch", "")) != "mlp":
		return {}
	var hdim := int(d.get("hidden_dim", 0))
	if hdim < MLP_HIDDEN_MIN or hdim > MLP_HIDDEN_MAX:
		return {}
	var expected_len := hdim * (OBS_LEN + 3) + 2
	var raw_w: Variant = d.get("weights", [])
	if not (raw_w is Array) or (raw_w as Array).size() != expected_len:
		return {}
	var parsed_w: Array[float] = []
	for wv in (raw_w as Array):
		if not _is_finite_number(wv):
			return {}
		parsed_w.append(float(wv))
	var jolt_ev_raw: Variant = d.get("jolt_eval_120hz", {})
	var jolt_ev_dict: Dictionary = (jolt_ev_raw as Dictionary).duplicate(true) if (jolt_ev_raw is Dictionary) else {}
	var res := {
		"weights": parsed_w,
		"hidden_dim": hdim,
		"meta": {
			"policy_id": str(d.get("policy_id", fallback_id)),
			"label": str(d.get("label", fallback_label)),
			"schema": RL_POLICY_V2_SCHEMA,
			"arch": "mlp",
			"hidden_dim": hdim,
			"obstacle_preset": str(d.get("obstacle_preset", "single_plush")),
			"training_world_id": str(d.get("training_world_id", "world-ccw-line-sq-adv-align")),
			"robot_config_sha256": str(d.get("robot_config_sha256", "")),
			"catalog_sha256": str(d.get("catalog_sha256", "")),
			"jolt_eval_120hz": jolt_ev_dict,
		},
	}
	_bundled_policy_cache[path] = res
	return res


static func _load_bundled_linear_policy(path: String, fallback_id: String, fallback_label: String) -> Dictionary:
	if _bundled_policy_cache.has(path):
		return _bundled_policy_cache[path] as Dictionary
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
	var jolt_ev_raw: Variant = d.get("jolt_eval_120hz", {})
	var jolt_ev_dict: Dictionary = (jolt_ev_raw as Dictionary).duplicate(true) if (jolt_ev_raw is Dictionary) else {}
	var res := {
		"weights": parsed_w,
		"meta": {
			"policy_id": str(d.get("policy_id", fallback_id)),
			"label": str(d.get("label", fallback_label)),
			"obstacle_preset": str(d.get("obstacle_preset", "single_plush")),
			"training_world_id": str(d.get("training_world_id", "world-ccw-line-sq-adv-align")),
			"robot_config_sha256": str(d.get("robot_config_sha256", "")),
			"catalog_sha256": str(d.get("catalog_sha256", "")),
			"jolt_eval_120hz": jolt_ev_dict,
		},
	}
	_bundled_policy_cache[path] = res
	return res


# Route planner forwarding seams
func _build_routes() -> void:
	_route_planner.last_ekf_cov_xy_trace = _ekf.get_covariance_xy_trace() if _is_zero_oracle_active() else 0.0
	_route_planner.build_routes()


func _compute_cw_merge_y(obs_list: Array = []) -> float:
	var cov_tr := _ekf.get_covariance_xy_trace() if _is_zero_oracle_active() else 0.0
	return _route_planner.compute_cw_merge_y(obs_list, cov_tr)


func _rebuild_lap_route(obs_list: Array) -> void:
	_route_planner.stall_spot_count = _watchdog.stall_spot_count
	var cov_tr := _ekf.get_covariance_xy_trace() if _is_zero_oracle_active() else 0.0
	_route_planner.rebuild_lap_route(obs_list, cov_tr)


func _rebuild_exit_pit_route_for_live_obstacles(pose_in: Vector3, live_obs: Array) -> void:
	var cov_tr := _ekf.get_covariance_xy_trace() if _is_zero_oracle_active() else 0.0
	_route_planner.rebuild_exit_pit_route(pose_in, live_obs, cov_tr)


func _rebuild_to_pit_route_for_live_obstacles(phase_name: String, pose_in: Vector3, live_obs: Array) -> void:
	var cov_tr := _ekf.get_covariance_xy_trace() if _is_zero_oracle_active() else 0.0
	_route_planner.rebuild_to_pit_route(phase_name, pose_in, live_obs, cov_tr)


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
	var cov_tr := _ekf.get_covariance_xy_trace() if _is_zero_oracle_active() else 0.0
	_route_planner.maybe_replan_sensed(pose_in, _vmap, _t, cov_tr)


func _maybe_replan_sensed_cw_enter(pose_in: Vector3) -> void:
	var cov_tr := _ekf.get_covariance_xy_trace() if _is_zero_oracle_active() else 0.0
	_route_planner.maybe_replan_sensed_cw_enter(pose_in, _vmap, _t, cov_tr)


func _update_supervisor_and_exchange(
	state: Dictionary,
	nav_pose: Vector3,
	true_pose: Vector3,
	lift_m: float,
	gate_open: float,
	cam_read: Dictionary,
	dt: float
) -> void:
	if _phase in ["DONE", "STOPPED"]:
		return

	var zero_oracle := _is_zero_oracle_active()
	var prev_phase := _phase
	if _phase == "WAIT_START":
		if start_trigger_mode == "switch_hold_5s":
			var sw_pressed := bool(state["start_switch"]) if state.has("start_switch") else true
			if sw_pressed:
				_start_match("switch_hold_5s")
				_phase = "SWITCH_HOLD"
		elif bool(state.get("start_switch", false)):
			_start_match("switch")
			_phase = "SWITCH_HOLD"
		elif bool(cam_read.get("flag_visible", false)):
			var seen_up := bool(cam_read.get("flag_up", false))
			if start_trigger_mode == "flag_lower":
				if not seen_up and _flag_armed:
					_flag_down_frames += 1
					_flag_down_s += dt
					if _flag_down_frames >= 3 or _flag_down_s >= 0.12:
						_start_match("flag_lower")
						_green_start = true
						_events["green_start"] = _t
						_phase = "ENTER"
				else:
					_flag_down_frames = 0
					_flag_down_s = 0.0
					if seen_up:
						_flag_up_frames += 1
						_flag_up_s += dt
						if not _flag_armed and (_flag_up_frames >= 10 or _flag_up_s >= 0.45):
							_flag_armed = true
			else:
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
				true_pose.x >= float(sb["x0"]) and true_pose.x <= float(sb["x1"])
				and true_pose.y >= float(sb["y0"]) and true_pose.y <= float(sb["y1"])
			)
			if not in_start and _t0 < 0.0:
				_start_match("early_move")
				_early_start = true
				_events["early_start"] = _t
				_phase = "ENTER"

	elif _phase == "SWITCH_HOLD":
		if _t0 >= 0.0 and (_t - _t0) >= 5.0:
			if start_trigger_mode == "switch_hold_5s":
				_green_start = true
				_events["green_start"] = _t
			_phase = "ENTER"

	elif _phase == "ENTER":
		if _route_done or bool(state.get("checker_crossing", false)):
			_entered = true
			_events["entered"] = _t
			_lap_ref_odo_m = _odometry_m
			_phase = "LAP"

	elif _phase == "LAP":
		if _box_source != "tag" and not _tag_votes.is_empty():
			_resolve_box(nav_pose)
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
				if _world != null and _world.lane_rule == "enforced" and nav_pose.x >= 38.0 and nav_pose.x <= 86.0:
					var enf_s_w := "low" if nav_pose.y < 24.0 else "high"
					_route_planner._enforced_lock_active = true
					_route_planner._enforced_lock_side = enf_s_w
					_route_planner._enforced_lock_outer = (nav_pose.y < 11.98) if enf_s_w == "low" else (nav_pose.y > 36.02)
				if contact_aware_lanes and zero_oracle:
					var cur_sensed := _vmap.vehicles()
					_route_planner.replanned_vehicle_count = cur_sensed.size()
					_rebuild_lap_route(cur_sensed)
				elif contact_aware_lanes and (controller_mode in ["classical", "rl_single_plush_policy", "rl_compact_8_5_policy", "rl_mlp_sensed_pico2_policy", "custom_rl_policy"]):
					if state.has("plush_obstacles_live") and (state["plush_obstacles_live"] is Array):
						_rebuild_lap_route(state["plush_obstacles_live"] as Array)
					elif not _sim_plush_live.is_empty():
						_rebuild_lap_route(_sim_plush_live)
				_route_planner._enforced_lock_active = false
				_route_index = 0
				_route_done = false

	elif _phase == "TO_PIT":
		if _box_source != "tag" and not _tag_votes.is_empty():
			_resolve_box(nav_pose)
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
				_exchange_sm.exchange_drop_anchor_in = Vector2(nav_pose.x, nav_pose.y)
				_has_sensed_blue_tire_est = false
				_phase = "EXCHANGE"

	elif _phase == "EXCHANGE":
		_step_exchange_machine(state, nav_pose, lift_m, gate_open, dt)

	elif _phase == "EXIT_PIT":
		if _route_done or bool(state.get("checker_crossing", false)):
			_lap_ref_odo_m = _odometry_m
			if _laps == 2:
				_flag_servo_up = true
			if zero_oracle and _world != null and _world.lane_rule == "enforced" and _ekf.get_covariance_xy_trace() > 0.5:
				var cur_sensed_relock := _vmap.vehicles()
				var relock_polys: Array[PackedVector2Array] = []
				for sv_r in cur_sensed_relock:
					var sp_r := SensorSuite.obstacle_to_polygon(sv_r)
					if sp_r.size() >= 3:
						relock_polys.append(sp_r)
				var b_ver := _world.barriers_version
				var i2c_fov_r := _i2c_fov_deg_cached if _i2c_enabled_cached else 0.0
				var i2c_sub_r := _i2c_sub_cnt_cached if _i2c_enabled_cached else 1
				var relock_wall_rays := _active_ekf_wall_rays()
				var n_wr := mini(relock_wall_rays.size(), _i2c_wall_cached_sample.size())
				for wi in range(n_wr):
					var samp: Variant = _i2c_wall_cached_sample[wi]
					if samp == null:
						continue
					var meas_d := float(samp)
					if not is_finite(meas_d) or meas_d <= 0.0 or meas_d > SensorSuite.MAX_RANGE_IN:
						continue
					var wr_d: Dictionary = relock_wall_rays[wi]
					var l_orig := Vector2(float(wr_d["forward_in"]), float(wr_d["lateral_in"]))
					var l_ang := float(wr_d["angle_rad"])
					var ep_r := _ekf.get_pose_in()
					var ro_r := SensorSuite.to_world(ep_r, l_orig)
					var ra_r := ep_r.z + l_ang
					var exp_d := _ekf._ray_cast_barriers_fast(ro_r, ra_r, _world.barriers_in, SensorSuite.MAX_RANGE_IN, b_ver)
					if exp_d < 0.0 or absf(meas_d - exp_d) > 4.0:
						continue
					if not relock_polys.is_empty():
						var d_occ := SensorSuite.ray_cast_polygons(ro_r, ra_r, relock_polys, SensorSuite.MAX_RANGE_IN)
						if d_occ >= 0.0 and d_occ < exp_d - 1.5:
							continue
					_ekf.update_range_wall(l_orig, l_ang, meas_d, _world.barriers_in, 0.55, 5.5, SensorSuite.MAX_RANGE_IN, i2c_fov_r, i2c_sub_r, 0.4, false, b_ver)
				nav_pose = _ekf.get_pose_in()
			if _world != null and _world.lane_rule == "enforced" and nav_pose.x >= 38.0 and nav_pose.x <= 86.0:
				var enf_s_ex := "low" if nav_pose.y < 24.0 else "high"
				_route_planner._enforced_lock_active = true
				_route_planner._enforced_lock_side = enf_s_ex
				_route_planner._enforced_lock_outer = (nav_pose.y < 11.98) if enf_s_ex == "low" else (nav_pose.y > 36.02)
			if contact_aware_lanes and zero_oracle:
				var cur_sensed_exit := _vmap.vehicles()
				_route_planner.replanned_vehicle_count = cur_sensed_exit.size()
				_rebuild_lap_route(cur_sensed_exit)
			elif contact_aware_lanes and (controller_mode in ["classical", "rl_single_plush_policy", "rl_compact_8_5_policy", "rl_mlp_sensed_pico2_policy", "custom_rl_policy"]):
				if state.has("plush_obstacles_live") and (state["plush_obstacles_live"] is Array):
					_rebuild_lap_route(state["plush_obstacles_live"] as Array)
				elif not _sim_plush_live.is_empty():
					_rebuild_lap_route(_sim_plush_live)
			_route_planner._enforced_lock_active = false
			_phase = "LAP"

	elif _phase == "PARK":
		if _box_source != "tag" and not _tag_votes.is_empty():
			_resolve_box(nav_pose)
		var box := _world.get_pit_box(_resolved_box) if _world != null else {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0}
		var true_box := _world.get_pit_box(_world.assigned_box) if _world != null else box
		# Referee scoring overlap strictly uses true_pose against true_box (_world.assigned_box);
		# autonomous PARK -> DONE decision uses nav_pose against nav box (_resolved_box).
		var true_poly := _get_robot_footprint(true_pose)
		var true_overlap := SensorSuite.overlap_fraction(true_poly, true_box)
		_park_overlap_frac = true_overlap
		var nav_overlap := SensorSuite.overlap_fraction(_get_robot_footprint(nav_pose), box)
		var tof_park_ok := true
		var park_aligned_in_box := true
		var front_tof := -1.0
		var park_check := {}
		var eff_y_ok := true
		var eff_front_deep := true
		var eff_front_ok := true
		var eff_sensed_ov_ok := true
		if zero_oracle and pit_align_entry:
			_park_tof_confirmed = false
			var box_cy_pchk := 0.5 * (float(box.get("y0", 18.0)) + float(box.get("y1", 30.0)))
			var hw_active_p := _hw_active_cached
			var tof_noisy := _sensor_noise_enabled or hw_active_p
			var i2c_on_p := _i2c_enabled_cached
			var fresh_sample := (not i2c_on_p) or _i2c_tof_fresh
			park_check = _zero_oracle_park_tof_check(nav_pose)
			var raw_has_xy := bool(park_check.get("has_x", false)) and bool(park_check.get("has_y", false))
			if fresh_sample:
				if raw_has_xy and not bool(park_check.get("wrong_box", false)):
					var ema_alpha := 0.25 if i2c_on_p else 0.15
					if _park_tof_ema_count <= 0:
						_park_tof_ema_front = float(park_check["front_tof"])
						_park_tof_ema_y = float(park_check["y_sensed"])
						_park_tof_ema_count = 1
					else:
						_park_tof_ema_front = lerpf(_park_tof_ema_front, float(park_check["front_tof"]), ema_alpha)
						_park_tof_ema_y = lerpf(_park_tof_ema_y, float(park_check["y_sensed"]), ema_alpha)
						_park_tof_ema_count += 1
				elif not bool(park_check.get("has_x", false)) or bool(park_check.get("wrong_box", false)):
					_park_tof_ema_count = 0
					_park_tof_confirm_streak = 0
			var use_ema := tof_noisy and _park_tof_ema_count > 0
			front_tof = _park_tof_ema_front if use_ema else float(park_check.get("front_tof", -1.0))
			var eff_y := _park_tof_ema_y if use_ema else float(park_check.get("y_sensed", -1.0))
			var park_wall_x0 := float(park_check.get("wall_x0", 1.0))
			var park_front_ox := float(park_check.get("front_origin_x", 5.0))
			var eff_x := (park_wall_x0 + (park_front_ox + front_tof) * absf(cos(nav_pose.z))) if (use_ema and cos(nav_pose.z) <= -0.965) else float(park_check.get("x_sensed", -1.0))
			if bool(park_check.get("can_reloc", false)) and ((not tof_noisy) or _park_tof_ema_count >= 3 or bool(park_check.get("wrong_box", false))):
				var reloc_x := float(park_check["x_sensed"]) if bool(park_check.get("wrong_box", false)) else eff_x
				var reloc_y := float(park_check["y_sensed"]) if bool(park_check.get("wrong_box", false)) else eff_y
				var reloc_thr := 2.2 if tof_noisy else 1.8
				if absf(reloc_x - nav_pose.x) > reloc_thr or absf(reloc_y - nav_pose.y) > reloc_thr:
					_ekf.init_pose(Vector3(reloc_x, reloc_y, nav_pose.z), 0.25, 0.25, 0.03)
					nav_pose = _ekf.get_pose_in()
					nav_overlap = SensorSuite.overlap_fraction(_get_robot_footprint(nav_pose), box)
			var eff_has_xy := raw_has_xy or (use_ema and _park_tof_ema_count >= 3 and bool(park_check.get("has_x", false)) and not bool(park_check.get("wrong_box", false)))
			var eff_sensed_ov := SensorSuite.overlap_fraction(_get_robot_footprint(Vector3(eff_x, eff_y, nav_pose.z)), box) if (eff_has_xy and cos(nav_pose.z) <= -0.965) else 0.0
			park_aligned_in_box = (_route_done or _pit_stage == "enter") and absf(nav_pose.y - box_cy_pchk) <= 2.65 and nav_pose.x <= 13.5 and cos(nav_pose.z) <= -0.965
			eff_y_ok = (bool(park_check.get("has_y", false)) or eff_has_xy) and absf(eff_y - box_cy_pchk) <= 2.65
			eff_front_deep = cos(nav_pose.z) <= -0.965 and front_tof >= 0.1 and front_tof <= 2.65
			eff_sensed_ov_ok = eff_has_xy and eff_sensed_ov >= 0.83
			var park_stall_cand := (
				park_aligned_in_box
				and eff_y_ok
				and eff_sensed_ov_ok
				and nav_overlap >= 0.83
				and cos(nav_pose.z) <= -0.965
				and front_tof >= 0.1
				and front_tof <= 3.35
				and absf(_sensed_v_in_s) < 0.5
			)
			var noisy_drop_hold := (
				tof_noisy
				and (not eff_has_xy)
				and (not bool(park_check.get("wrong_box", false)))
				and park_aligned_in_box
				and nav_overlap >= 0.83
				and absf(_sensed_v_in_s) < 0.5
				and _park_stalled_box_s > 0.0
			)
			if park_stall_cand:
				_park_stalled_box_s += maxf(0.0, dt)
			elif not noisy_drop_hold:
				_park_stalled_box_s = 0.0
			eff_front_ok = eff_front_deep or (_park_stalled_box_s >= 0.4 and front_tof >= 0.1 and front_tof <= 3.35)
			var sample_confirmed := park_aligned_in_box and eff_front_ok and eff_y_ok and eff_sensed_ov_ok
			var req_confirm := (4 if i2c_on_p else 8) if tof_noisy else 1
			if fresh_sample:
				if sample_confirmed:
					_park_tof_confirm_streak += 1
				else:
					_park_tof_confirm_streak = maxi(0, _park_tof_confirm_streak - 1)
			if sample_confirmed and _park_tof_confirm_streak >= req_confirm:
				_park_tof_confirmed = true
			tof_park_ok = _park_tof_confirmed
		if pit_align_entry:
			var cg_park := _pit_corner_and_goal()
			var g_park: Vector2 = cg_park[1]
			var park_dist := Vector2(nav_pose.x, nav_pose.y).distance_to(g_park)
			var req_park_ov := 0.82 if zero_oracle else 0.75
			var y_park_ok := (not zero_oracle) or eff_y_ok
			var tof_wall_seated := zero_oracle and park_aligned_in_box and _park_tof_confirmed and y_park_ok and nav_overlap >= 0.80 and eff_front_ok and eff_sensed_ov_ok
			if tof_park_ok and y_park_ok and ((nav_overlap >= req_park_ov and park_dist < 3.0) or (nav_overlap >= 0.84 and park_dist < 4.8) or tof_wall_seated):
				_parked = (true_overlap >= 0.75)
				_events["parked"] = _t
				_phase = "DONE"
		if _phase == "PARK":
			if (_route_done and tof_park_ok) or (not zero_oracle and bool(state.get("in_assigned_box", false))):
				var req_done_ov := 0.82 if (zero_oracle and pit_align_entry) else 0.75
				var y_done_ok := (not zero_oracle) or (not pit_align_entry) or eff_y_ok
				var tof_wall_done := zero_oracle and pit_align_entry and park_aligned_in_box and _park_tof_confirmed and y_done_ok and nav_overlap >= 0.80 and eff_front_ok and eff_sensed_ov_ok
				var nav_ok := ((nav_overlap >= req_done_ov) or tof_wall_done or (not zero_oracle and bool(state.get("in_assigned_box", false)))) and y_done_ok
				if nav_ok:
					_parked = (true_overlap >= 0.75) or (not zero_oracle and bool(state.get("in_assigned_box", false)))
					_events["parked"] = _t
					_phase = "DONE"
	else:
		_park_tof_ema_count = 0
		_park_tof_confirm_streak = 0
		_park_stalled_box_s = 0.0

	if _phase != prev_phase or _route_name.is_empty():
		_set_route_for_phase(_phase)


func _step_exchange_machine(state: Dictionary, pose_in: Vector3, lift_m: float, gate_open: float, dt: float) -> void:
	var zero_oracle := _is_zero_oracle_active()
	var has_ext_tire := state.has("blue_tire_in_intake")
	var pit_fixture_on := _world.pit_fixture_enabled if _world != null else true
	var mech_id := _cfg.mechanism_id if _cfg != null else "fork_and_54mm_gate"
	var bare_floor_capable := (mech_id == "beveled_wedge_roller_scoop" or mech_id == "bore_mandrel_fork")
	var surrogate_bare_floor_blocked := (not has_ext_tire) and (not pit_fixture_on) and (not bare_floor_capable)
	var sensed_p := _ekf.get_pose_in() if zero_oracle else pose_in
	var ps_read := _sample_pocket_sensor(state)
	var ctx := {
		"state": state,
		"sensed_pose_in": sensed_p,
		"true_pose_in": _sim_pose_in,
		"pose_in": sensed_p,
		"lift_m": lift_m,
		"gate_open": gate_open,
		"t_s": _t,
		"sim_v_in_s": _sensed_v_in_s if zero_oracle else _sim_v_in_s,
		"phase": _phase,
		"resolved_box": _resolved_box,
		"cam_read": _last_cam_read,
		"tine_touch": bool(state.get("tine_touch", state.get("blue_tire_in_intake", _sim_blue_tire_in_intake))),
		"gate_touch": bool(state.get("gate_touch", _sim_gate_open <= 0.15 and _sim_blue_tire_in_intake)),
		"has_pocket_sensor": bool(ps_read.get("enabled", false)),
		"pocket_sensor_detected": bool(ps_read.get("detected", false)),
		"pocket_sensor_range_mm": float(ps_read.get("range_mm", -1.0)),
		"pocket_sensor_seated": bool(ps_read.get("seated", false)),
		"live_physics": has_ext_tire,
		"oracle_free": zero_oracle,
		"pit_fixture_enabled": pit_fixture_on,
		"surrogate_intake_ok": _sim_blue_tire_in_intake,
		"surrogate_bare_floor_blocked": surrogate_bare_floor_blocked,
	}
	var prev_sub := _exchange_subphase
	var res := _exchange_sm.step_exchange_machine(ctx, dt)
	var evs: Dictionary = res.get("events", {}) as Dictionary
	for k in evs.keys():
		_events[k] = evs[k]
	if _exchange_subphase == "stage_blue" and prev_sub != "stage_blue":
		_has_sensed_blue_tire_est = false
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
	var blue_carry_active := _blue_tire_carried or _exchange_sm.is_blue_carry_pending() or (_phase == "EXIT_PIT" and _exchange_result == "done" and not _blue_revoked)
	var lift_target_m := 0.045 if (_red_tire_carried or blue_carry_active or (_phase == "PARK" and has_pickup_cfg)) else 0.0
	var gate_target_open := 1.0 if (_phase == "PARK" and has_pickup_cfg and not blue_carry_active and not _red_tire_carried) else 0.0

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
		if _phase == "PARK" and _is_zero_oracle_active() and _pit_stage == "enter" and cos(pose_in.z) <= -0.965 and pose_in.x <= 13.5:
			var chk_early := _zero_oracle_park_tof_check(pose_in)
			var box_early := _world.get_pit_box(_resolved_box) if _world != null else {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0}
			var box_cy_early := 0.5 * (float(box_early.get("y0", 18.0)) + float(box_early.get("y1", 30.0)))
			var nav_ov_early := SensorSuite.overlap_fraction(_get_robot_footprint(pose_in), box_early)
			if absf(pose_in.y - box_cy_early) <= 2.65 and bool(chk_early.get("y_ok", false)) and bool(chk_early.get("front_deep", false)) and bool(chk_early.get("sensed_ov_ok", false)) and nav_ov_early >= 0.82:
				var f_tof_early := _park_tof_ema_front if (_park_tof_ema_count > 0) else float(chk_early.get("front_tof", -1.0))
				if f_tof_early >= 0.1 and f_tof_early <= 1.85:
					return {
						"v_cmd": 0.0,
						"w_cmd": 0.0,
						"lift_target_m": lift_target_m,
						"gate_target_open": gate_target_open,
					}
		if not (_route_planner.to_pit_detour_active and _pit_stage == "approach"):
			var pc := _pit_entry_command(pose_in, lift_target_m, gate_target_open)
			if not pc.is_empty():
				return pc

	if pit_align_entry and _phase == "PARK" and _is_zero_oracle_active() and (_route_done or _pit_stage == "enter"):
		var g_cmd_creep: Vector2 = _pit_corner_and_goal()[1]
		var chk_creep := _zero_oracle_park_tof_check(pose_in)
		var f_tof_park := float(chk_creep.get("front_tof", -1.0))
		var eff_f_creep := _park_tof_ema_front if (_park_tof_ema_count > 0) else f_tof_park
		if _route_done and (pose_in.x > 13.5 or (pose_in.x >= 12.6 and (bool(chk_creep.get("wrong_box", false)) or absf(pose_in.y - g_cmd_creep.y) > 3.5))):
			_route_done = false
			_pit_stage = "approach"
			if _routes.has("PARK"):
				var rp_park: RoutePath = _routes["PARK"]
				if rp_park != null and not rp_park.pts.is_empty():
					_route_index = rp_park.nearest(pose_in.x, pose_in.y, 0, rp_park.pts.size())
		elif pose_in.x <= 15.5:
			if pose_in.x <= 13.0 and bool(chk_creep.get("wrong_box", false)):
				if pose_in.x >= 12.6 and f_tof_park >= 7.5:
					_route_done = false
					_pit_stage = "approach"
				else:
					var lat_rev_err := clampf(g_cmd_creep.y - pose_in.y, -2.0, 2.0)
					var pi_err_rev := SensorSuite.wrap_angle(PI + clampf(lat_rev_err * 0.18, -0.25, 0.25) - pose_in.z)
					return {
						"v_cmd": -0.32,
						"w_cmd": clampf(1.2 * pi_err_rev, -0.35, 0.35),
						"lift_target_m": lift_target_m,
						"gate_target_open": gate_target_open,
					}
			elif pose_in.x <= 13.0 and cos(pose_in.z) > -0.965:
				var yaw_err := SensorSuite.wrap_angle(PI - pose_in.z)
				return {
					"v_cmd": 0.0,
					"w_cmd": clampf(1.6 * yaw_err, -0.55, 0.55),
					"lift_target_m": lift_target_m,
					"gate_target_open": gate_target_open,
				}
			elif (not _park_tof_confirmed) and eff_f_creep > 1.55 and eff_f_creep <= 18.0:
				var lat_err := clampf(g_cmd_creep.y - pose_in.y, -2.0, 2.0)
				var target_yaw := SensorSuite.wrap_angle(PI - clampf(lat_err * 0.22, -0.30, 0.30))
				var pi_err := SensorSuite.wrap_angle(target_yaw - pose_in.z)
				return {
					"v_cmd": 0.24,
					"w_cmd": clampf(1.35 * pi_err, -0.45, 0.45),
					"lift_target_m": lift_target_m,
					"gate_target_open": gate_target_open,
				}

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

	if controller_mode in ["rl_single_plush_policy", "rl_compact_8_5_policy", "rl_mlp_sensed_pico2_policy", "rl_v2_policy", "rl_v3_primary_policy", "custom_rl_policy"]:
		var weights := _active_policy_weights()
		var obs_state := state
		if _is_zero_oracle_active():
			obs_state = state.duplicate()
			obs_state["use_ekf_obs"] = true
			obs_state["pose_in"] = pose_in
			obs_state["v_in_s"] = _sensed_v_in_s
			obs_state["w_rad_s"] = _sensed_w_rad_s
		var mlp_h := 0
		if controller_mode == "custom_rl_policy" and _custom_policy_arch == "mlp":
			mlp_h = _custom_policy_hidden_dim
		elif controller_mode == "rl_mlp_sensed_pico2_policy":
			mlp_h = _rl_mlp_sensed_pico2_hidden_dim
		if mlp_h >= MLP_HIDDEN_MIN and weights.size() == mlp_h * (OBS_LEN + 3) + 2:
			var obs_m := build_observation(obs_state)
			_last_obs_vec = obs_m
			var act_m := _eval_mlp_policy(weights, obs_m, mlp_h)
			return {
				"v_cmd": float(act_m.x),
				"w_cmd": float(act_m.y),
				"lift_target_m": lift_target_m,
				"gate_target_open": gate_target_open,
			}
		if weights.size() == POLICY_WEIGHT_COUNT:
			var obs := build_observation(obs_state)
			_last_obs_vec = obs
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

	var lookahead_in := (5.0 if (_phase == "LAP") else 4.2) if pico2_firmware_loop_enabled else 4.0
	var target_info := _target_for_pose(pose_in, lookahead_in)
	var tp: Vector2 = target_info["point"]
	var remaining := maxf(
		float(target_info["remaining"]),
		Vector2(pose_in.x, pose_in.y).distance_to(r.pts[r.pts.size() - 1])
	)
	var alpha := SensorSuite.wrap_angle(atan2(tp.y - pose_in.y, tp.x - pose_in.x) - pose_in.z)
	var v := _cruise_in_s * _speed_scale
	if pico2_firmware_loop_enabled:
		# DriveShaper already caps wheel speed at 0.8 * no-load (~19.8 in/s) and ramps accel/decel smoothly,
		# so open straights can request full straight speed while corners brake cleanly within 1.0 m/s^2.
		v = maxf(v, _v_max_in_s * _speed_scale)
	var decel_eff := minf(_a_max_in_s2, 42.0) if pico2_firmware_loop_enabled else _a_max_in_s2
	v = minf(v, sqrt(2.0 * decel_eff * 0.5 * maxf(0.0, remaining)) + 0.5)

	var s0 := r.s[clampi(_route_index, 0, r.s.size() - 1)]
	var a0 := r.at(s0)
	var a1 := r.at(s0 + 2.5)
	var a2 := r.at(s0 + 5.0)
	var turn := absf(SensorSuite.wrap_angle(atan2(a2.y - a1.y, a2.x - a1.x) - atan2(a1.y - a0.y, a1.x - a0.x)))
	if pico2_firmware_loop_enabled:
		# Shaper-aware lookahead corner braking (6.5-9.0 in) matching DriveShaper's 1.0 m/s^2 brake & 4.5 rad/s^2 yaw limits
		var a3 := r.at(s0 + 6.5)
		var a4 := r.at(s0 + 9.0)
		var turn_mid := absf(SensorSuite.wrap_angle(atan2(a3.y - a2.y, a3.x - a2.x) - atan2(a2.y - a1.y, a2.x - a1.x)))
		var turn_far := absf(SensorSuite.wrap_angle(atan2(a4.y - a3.y, a4.x - a3.x) - atan2(a3.y - a2.y, a3.x - a2.x)))
		var turn_span := absf(SensorSuite.wrap_angle(atan2(a4.y - a3.y, a4.x - a3.x) - atan2(a1.y - a0.y, a1.x - a0.x)))
		var max_turn := maxf(turn, maxf(turn_mid, turn_far))
		if _phase in ["EXIT_PIT", "TO_PIT", "PARK"] and pose_in.x >= 20.0 and pose_in.x < 37.5 and pose_in.y >= 24.0:
			v = minf(v, 0.65 * _cruise_in_s)
		if max_turn > 0.36 or turn_span > 0.85 or absf(alpha) > deg_to_rad(28.0):
			v = minf(v, 0.56 * _cruise_in_s)
		elif max_turn > 0.20 or turn_span > 0.45 or absf(alpha) > deg_to_rad(16.0):
			v = minf(v, 0.78 * _cruise_in_s)
	else:
		if turn > 0.45 or absf(alpha) > deg_to_rad(30.0):
			v = minf(v, 0.4 * _cruise_in_s)
		elif contact_aware_lanes and _phase == "LAP" and (turn > 0.20 or absf(alpha) > deg_to_rad(15.0)):
			v = minf(v, 0.65 * _cruise_in_s)
	var eff_cmd_cd := _sensed_contact_cooldown_s if _is_zero_oracle_active() else _contact_cooldown_s
	if eff_cmd_cd > 0.0:
		v *= 0.5
	if absf(alpha) > deg_to_rad(60.0):
		var w_hard := clampf(1.3 * alpha, -0.75, 0.75) if pico2_firmware_loop_enabled else (1.0 if alpha >= 0.0 else -1.0)
		return {
			"v_cmd": 0.0,
			"w_cmd": w_hard,
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}
	var w := 2.0 * v * sin(alpha) / lookahead_in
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
	var zero_oracle := _is_zero_oracle_active()
	var using_external_pose := state.has("pose_in") and (state["pose_in"] is Vector3)
	var nav_pose := _ekf.get_pose_in() if zero_oracle else pose_in
	var target_pt: Vector2 = _target_for_pose(nav_pose, 4.0)["point"]
	var active_obs: Array = _vmap.vehicles() if zero_oracle else (state.get("plush_obstacles_live", _sim_plush_live) as Array)
	var has_live := true if zero_oracle else (state.has("plush_obstacles_live") if using_external_pose else not _sim_plush_live.is_empty())
	var ctx := {
		"pose_in": nav_pose,
		"odometry_pose_in": nav_pose,
		"phase": _phase,
		"t_s": _t,
		"has_live_obs": has_live,
		"active_obstacles": active_obs,
		"encoder_delta": state.get("encoder_delta", _last_encoder_delta_step),
		"tilt_deg": float(state.get("tilt_deg", 0.0)),
		"oracle_free": zero_oracle,
		"target_pt": target_pt,
		"pit_align_entry": pit_align_entry,
		"enforced_lanes": (_world != null and _world.lane_rule == "enforced"),
	}
	if pit_align_entry and (_phase in ["TO_PIT", "PARK"]):
		var cg := _pit_corner_and_goal()
		ctx["pit_corner_pt"] = cg[0] as Vector2
	var res := _watchdog.update_stall_watchdog(ctx, cmd, dt)
	var use_region_rp := (_world == null or _world.lane_rule != "enforced") and _phase == "LAP"
	_route_planner.stall_spot_count = maxi(_watchdog.stall_spot_count, _watchdog.region_stall_count) if use_region_rp else _watchdog.stall_spot_count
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
		_handle_stall_replan(state, nav_pose, res.get("nearest_obs", {}) as Dictionary, float(res.get("nearest_dist", 14.0)))


func _handle_stall_replan(state: Dictionary, pose_in: Vector3, nearest_obs: Dictionary, nearest_dist: float) -> void:
	var zero_oracle := _is_zero_oracle_active()
	var cov_tr := _ekf.get_covariance_xy_trace() if zero_oracle else 0.0
	var live_obs: Array = []
	var has_live := false
	if zero_oracle:
		live_obs = _vmap.vehicles()
		has_live = true
	elif state.has("plush_obstacles_live") and (state["plush_obstacles_live"] is Array):
		live_obs = state["plush_obstacles_live"] as Array
		has_live = true
	elif not _sim_plush_live.is_empty():
		live_obs = _sim_plush_live
		has_live = true

	if _phase == "LAP" and has_live:
		var use_region_replan := _world == null or _world.lane_rule != "enforced"
		_route_planner.stall_spot_count = maxi(_watchdog.stall_spot_count, _watchdog.region_stall_count) if use_region_replan else _watchdog.stall_spot_count
		_route_planner.replan_lap_after_stall(pose_in, live_obs, nearest_obs, nearest_dist, _vmap, cov_tr)
	elif _phase == "EXIT_PIT" and (contact_aware_lanes or pit_align_entry) and has_live:
		_rebuild_exit_pit_route_for_live_obstacles(pose_in, live_obs)
	elif (_phase in ["TO_PIT", "PARK"]) and (contact_aware_lanes or pit_align_entry) and has_live:
		if _phase == "PARK" and pit_align_entry and pose_in.x >= 10.2 and pose_in.x <= 18.0 and (_sensed_vehicle_contact_tick or (not nearest_obs.is_empty() and nearest_dist < 8.5) or _watchdog.stall_spot_count >= 2):
			_exchange_sm.advance_park_y_alt_offset()
			_pit_stage = "to_corner"
			_route_done = false
		_rebuild_to_pit_route_for_live_obstacles(_phase, pose_in, live_obs)


func _exchange_subphase_command(state: Dictionary, pose_in: Vector3) -> Dictionary:
	var zero_oracle := _is_zero_oracle_active()
	var sensed_p := _ekf.get_pose_in() if zero_oracle else pose_in
	var has_ext_tire := state.has("blue_tire_in_intake")
	var ps_read := _last_pocket_sensor_read if not _last_pocket_sensor_read.is_empty() else _sample_pocket_sensor(state)
	return _exchange_sm.exchange_subphase_command({
		"state": state,
		"pose_in": sensed_p,
		"sensed_pose_in": sensed_p,
		"true_pose_in": _sim_pose_in,
		"cam_read": _last_cam_read,
		"tine_touch": bool(state.get("tine_touch", state.get("blue_tire_in_intake", _sim_blue_tire_in_intake))),
		"gate_touch": bool(state.get("gate_touch", _sim_gate_open <= 0.15 and _sim_blue_tire_in_intake)),
		"has_pocket_sensor": bool(ps_read.get("enabled", false)),
		"pocket_sensor_detected": bool(ps_read.get("detected", false)),
		"pocket_sensor_range_mm": float(ps_read.get("range_mm", -1.0)),
		"pocket_sensor_seated": bool(ps_read.get("seated", false)),
		"live_physics": has_ext_tire,
		"oracle_free": zero_oracle,
		"resolved_box": _resolved_box,
	})


func _active_policy_weights() -> Array[float]:
	if controller_mode == "rl_single_plush_policy":
		return _rl_single_plush_weights
	if controller_mode == "rl_compact_8_5_policy":
		return _rl_compact_8_5_weights
	if controller_mode == "rl_mlp_sensed_pico2_policy":
		return _rl_mlp_sensed_pico2_weights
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


func _step_pico2_firmware_loop(
	v_cmd: float,
	w_cmd: float,
	cur_v_m_s: float,
	cur_w_rad_s: float,
	dt: float,
	ext_enc_delta: Variant = null
) -> Vector2:
	if dt <= 0.0:
		return Vector2(v_cmd, w_cmd)
	var eff_cfg := _cfg if _cfg != null else RobotConfig.new()
	var wheel_r_m := maxf(0.005, (eff_cfg.wheel_diameter_mm * 0.5) * 0.001)
	var half_track_m := maxf(0.02, (eff_cfg.track_mm * 0.5) * 0.001)
	var cpr_x1 := maxf(1.0, float(eff_cfg.motor_output_cpr) * 0.25)

	# DriveShaper params matching firmware/pico2/config.py + drive.py
	var max_wheel_rpm := maxf(10.0, eff_cfg.motor_no_load_rpm * (eff_cfg.source_voltage_v / maxf(1e-6, eff_cfg.motor_voltage_v)) * 0.8)
	var max_wheel_speed_m_s := max_wheel_rpm / RAD_S_TO_RPM * wheel_r_m
	var max_accel := 0.6
	var max_brake := 1.0
	var max_yaw_accel := 4.5

	var req_v_m_s := clampf(v_cmd, -1.0, 1.0) * _v_max_in_s * RobotConfig.IN_TO_M
	var req_w_rad_s := clampf(w_cmd, -1.0, 1.0) * _w_max_rad_s

	# WheelSpeedController params matching firmware/pico2/motor.py (strictly parity-exact: kff=1/150, kp=0.004, ki=0.03)
	var k_rpm_l := float(_hw_noise.get("k_rpm_per_duty_l", 0.0)) if not _hw_noise.is_empty() else 0.0
	var k_rpm_r := float(_hw_noise.get("k_rpm_per_duty_r", 0.0)) if not _hw_noise.is_empty() else 0.0
	if k_rpm_l <= 0.0 and eff_cfg.k_rpm_per_duty_l > 0.0:
		k_rpm_l = eff_cfg.k_rpm_per_duty_l
	if k_rpm_r <= 0.0 and eff_cfg.k_rpm_per_duty_r > 0.0:
		k_rpm_r = eff_cfg.k_rpm_per_duty_r
	var max_rpm_l := k_rpm_l if k_rpm_l > 0.0 else eff_cfg.motor_no_load_rpm
	var max_rpm_r := k_rpm_r if k_rpm_r > 0.0 else eff_cfg.motor_no_load_rpm
	var kff_l := 1.0 / maxf(1.0, max_rpm_l)
	var kff_r := 1.0 / maxf(1.0, max_rpm_r)
	var raw_db_l := float(_hw_noise.get("deadband_duty_l", 0.0)) if not _hw_noise.is_empty() else 0.0
	var raw_db_r := float(_hw_noise.get("deadband_duty_r", 0.0)) if not _hw_noise.is_empty() else 0.0
	if absf(raw_db_l) <= 1e-9 and absf(eff_cfg.deadband_duty_l) > 1e-9:
		raw_db_l = eff_cfg.deadband_duty_l
	if absf(raw_db_r) <= 1e-9 and absf(eff_cfg.deadband_duty_r) > 1e-9:
		raw_db_r = eff_cfg.deadband_duty_r
	var static_l := clampf(raw_db_l, 0.0, 0.9)
	var static_r := clampf(raw_db_r, 0.0, 0.9)
	var kp := 0.004
	var ki := 0.03
	var max_slew := 4.0

	# True 200 Hz (5.0 ms) accumulator across 120 Hz (8.333 ms) ticks with count-conserving slipped encoder feedback
	var has_ext_enc := ext_enc_delta is Vector2
	var ext_enc_rate := (ext_enc_delta as Vector2) / dt if has_ext_enc else Vector2.ZERO
	var prev_accum := _pico2_accum_s
	_pico2_accum_s += dt
	var n_ticks := int(floor((_pico2_accum_s + 1e-9) / PICO2_DT_S))
	if n_ticks <= 0:
		if has_ext_enc:
			_pico2_carry_enc += ext_enc_delta as Vector2
		return Vector2(
			clampf(0.5 * (_pico2_last_duty_l + _pico2_last_duty_r), -1.0, 1.0),
			clampf(0.5 * (_pico2_last_duty_r - _pico2_last_duty_l), -1.0, 1.0)
		)

	var sub_dt := PICO2_DT_S
	for ti in range(n_ticks):
		_pico2_accum_s = maxf(0.0, _pico2_accum_s - PICO2_DT_S)
		_pico2_tick_count += 1
		# 1. DriveShaper._fit & coupled accel/yaw budget
		var tgt_v := req_v_m_s
		var tgt_w := req_w_rad_s
		var fastest_tgt := absf(tgt_v) + half_track_m * absf(tgt_w)
		if fastest_tgt > max_wheel_speed_m_s and fastest_tgt > 1e-9:
			var sc := max_wheel_speed_m_s / fastest_tgt
			tgt_v *= sc
			tgt_w *= sc
		var slowing := (tgt_v * _pico2_shaper_speed_m_s < 0.0) or (absf(tgt_v) < absf(_pico2_shaper_speed_m_s))
		var speed_step := (max_brake if slowing else max_accel) * sub_dt
		var yaw_step := max_yaw_accel * sub_dt
		var dv := clampf(tgt_v - _pico2_shaper_speed_m_s, -speed_step, speed_step)
		var dw := clampf(tgt_w - _pico2_shaper_yaw_rad_s, -yaw_step, yaw_step)
		var load := absf(dv) / maxf(1e-9, speed_step) + absf(dw) / maxf(1e-9, yaw_step)
		if load > 1.0:
			dv /= load
			dw /= load
		var nv := _pico2_shaper_speed_m_s + dv
		var nw := _pico2_shaper_yaw_rad_s + dw
		var fastest_n := absf(nv) + half_track_m * absf(nw)
		if fastest_n > max_wheel_speed_m_s and fastest_n > 1e-9:
			var scn := max_wheel_speed_m_s / fastest_n
			nv *= scn
			nw *= scn
		_pico2_shaper_speed_m_s = nv
		_pico2_shaper_yaw_rad_s = nw

		var target_rpm_l := ((nv - half_track_m * nw) / wheel_r_m) * RAD_S_TO_RPM
		var target_rpm_r := ((nv + half_track_m * nw) / wheel_r_m) * RAD_S_TO_RPM
		_pico2_last_target_rpm_l = target_rpm_l
		_pico2_last_target_rpm_r = target_rpm_r

		# 2. Quantized encoder rpm measurement (prefer real slipped encoder_delta, fallback to body kinematics)
		if has_ext_enc:
			var tick_enc := Vector2.ZERO
			if ti == 0:
				var take_dt := maxf(0.0, PICO2_DT_S - prev_accum)
				tick_enc = _pico2_carry_enc + ext_enc_rate * take_dt
				_pico2_carry_enc = Vector2.ZERO
			else:
				tick_enc = ext_enc_rate * PICO2_DT_S
			_pico2_enc_accum += tick_enc
		else:
			var omega_l := (cur_v_m_s - half_track_m * cur_w_rad_s) / wheel_r_m
			var omega_r := (cur_v_m_s + half_track_m * cur_w_rad_s) / wheel_r_m
			_pico2_enc_accum.x += (omega_l * sub_dt / TAU) * cpr_x1
			_pico2_enc_accum.y += (omega_r * sub_dt / TAU) * cpr_x1
		var cl := int(floor(_pico2_enc_accum.x))
		var cr := int(floor(_pico2_enc_accum.y))
		var dc_l := float(cl - _pico2_enc_counts.x)
		var dc_r := float(cr - _pico2_enc_counts.y)
		_pico2_enc_counts = Vector2i(cl, cr)
		var meas_rpm_l := (dc_l / cpr_x1 / sub_dt) * 60.0
		var meas_rpm_r := (dc_r / cpr_x1 / sub_dt) * 60.0

		# 3. Left/Right PI WheelSpeedController with anti-windup & 16-bit PWM quantization
		var des_l := 0.0
		if absf(target_rpm_l) <= 1e-9:
			_pico2_pi_int_l = 0.0
			des_l = 0.0
		else:
			var err_l := target_rpm_l - meas_rpm_l
			var ff_l := kff_l * target_rpm_l + (static_l if target_rpm_l > 0.0 else -static_l)
			var cand_l := _pico2_pi_int_l + ki * err_l * sub_dt
			var unsat_l := ff_l + kp * err_l + cand_l
			if (unsat_l > 1.0 and err_l > 0.0) or (unsat_l < -1.0 and err_l < 0.0):
				cand_l = _pico2_pi_int_l
			_pico2_pi_int_l = cand_l
			des_l = clampf(ff_l + kp * err_l + _pico2_pi_int_l, -1.0, 1.0)
		var max_step_pwm := max_slew * sub_dt
		_pico2_pi_out_l = clampf(des_l, _pico2_pi_out_l - max_step_pwm, _pico2_pi_out_l + max_step_pwm)

		var des_r := 0.0
		if absf(target_rpm_r) <= 1e-9:
			_pico2_pi_int_r = 0.0
			des_r = 0.0
		else:
			var err_r := target_rpm_r - meas_rpm_r
			var ff_r := kff_r * target_rpm_r + (static_r if target_rpm_r > 0.0 else -static_r)
			var cand_r := _pico2_pi_int_r + ki * err_r * sub_dt
			var unsat_r := ff_r + kp * err_r + cand_r
			if (unsat_r > 1.0 and err_r > 0.0) or (unsat_r < -1.0 and err_r < 0.0):
				cand_r = _pico2_pi_int_r
			_pico2_pi_int_r = cand_r
			des_r = clampf(ff_r + kp * err_r + _pico2_pi_int_r, -1.0, 1.0)
		_pico2_pi_out_r = clampf(des_r, _pico2_pi_out_r - max_step_pwm, _pico2_pi_out_r + max_step_pwm)

		# 16-bit PWM quantization
		_pico2_last_duty_l = roundf(_pico2_pi_out_l * 65535.0) / 65535.0
		_pico2_last_duty_r = roundf(_pico2_pi_out_r * 65535.0) / 65535.0

	if has_ext_enc:
		_pico2_carry_enc = ext_enc_rate * _pico2_accum_s

	var out_v := clampf(0.5 * (_pico2_last_duty_l + _pico2_last_duty_r), -1.0, 1.0)
	var out_w := clampf(0.5 * (_pico2_last_duty_r - _pico2_last_duty_l), -1.0, 1.0)
	return Vector2(out_v, out_w)


func _step_internal_kinematics(v_cmd: float, w_cmd: float, lift_target_m: float, gate_target_open: float, dt: float) -> void:
	if dt <= 0.0:
		return
	var eff_cfg := _cfg if _cfg != null else RobotConfig.new()
	var substeps := maxi(1, int(roundf(dt / PICO2_DT_S))) if pico2_firmware_loop_enabled else maxi(1, int(ceilf(dt * 80.0 - 1e-6)))
	var sub_dt := dt / float(substeps)

	_sim_wall_contact_tick = false
	_sim_pit_wall_contact_tick = false
	_sim_vehicle_contact_tick = false
	_sim_last_enc_delta = Vector2.ZERO

	var mj := eff_cfg.to_mujoco_params()
	var base_mass_kg := maxf(0.1, float(mj.get("total_mass_kg", eff_cfg.get_total_mass_kg())))
	var base_inertia := maxf(1e-4, float(mj.get("yaw_inertia_kg_m2", 0.015)))
	var base_com_v: Variant = mj.get("com_local_m", Vector3(0.0, 0.04, 0.0))
	var base_com: Vector3 = base_com_v as Vector3 if (base_com_v is Vector3) else Vector3(0.0, 0.04, 0.0)
	var tire_kg := (_world.tire_mass_g * 0.001) if _world != null else 0.078
	var carried_count := (1 if _red_tire_carried else 0) + (1 if _blue_tire_carried else 0)
	var carried_tire_kg := float(carried_count) * tire_kg
	var eff_mass := base_mass_kg + carried_tire_kg
	var pocket_x_m := minf(0.082, maxf(0.050, 0.5 * eff_cfg.chassis_length_in * RobotConfig.IN_TO_M - 0.044))
	var eff_inertia := base_inertia + carried_tire_kg * pocket_x_m * pocket_x_m
	var eff_com := base_com
	if carried_tire_kg > 0.0:
		var pocket_pos := Vector3(pocket_x_m, _sim_lift_m + 0.016, 0.0)
		eff_com = (base_mass_kg * base_com + carried_tire_kg * pocket_pos) / eff_mass

	var mu_eff := eff_cfg.surface_mu
	if not _hw_noise.is_empty() and not bool(_hw_noise.get("is_nominal", true)):
		mu_eff = maxf(0.05, eff_cfg.surface_mu * float(_hw_noise.get("surface_mu_scale", 1.0)))

	var cpr_x1 := maxf(1.0, float(eff_cfg.motor_output_cpr) * 0.25)
	var r_arm := RobotDynamics.compute_winding_armature_ohm(eff_cfg)
	var barriers: Array = _world.get_physical_barriers_readonly() if _world != null else []
	var is_round := eff_cfg.chassis_shape == "round"
	var robot_r_in := 0.5 * eff_cfg.chassis_width_in
	var robot_hl_in := 0.5 * eff_cfg.chassis_length_in
	var robot_hw_in := 0.5 * eff_cfg.chassis_width_in
	var plush_mass_scale := float(_hw_noise.get("plush_mass_scale", 1.0)) if (not _hw_noise.is_empty() and not bool(_hw_noise.get("is_nominal", true))) else 1.0
	var plush_fric_scale := float(_hw_noise.get("plush_friction_scale", 1.0)) if (not _hw_noise.is_empty() and not bool(_hw_noise.get("is_nominal", true))) else 1.0
	var eff_plush_mass := maxf(0.05, PLUSH_MASS_KG * plush_mass_scale)
	var eff_plush_mu := maxf(0.10, PLUSH_MU * plush_fric_scale)

	for _si in range(substeps):
		var eff_v_cmd := clampf(v_cmd, -1.0, 1.0)
		var eff_w_cmd := clampf(w_cmd, -1.0, 1.0)
		if pico2_firmware_loop_enabled:
			var shaped := _step_pico2_firmware_loop(eff_v_cmd, eff_w_cmd, _sim_vx_m_s, _sim_w_rad_s, sub_dt)
			eff_v_cmd = float(shaped.x)
			eff_w_cmd = float(shaped.y)

		var prev_vx := _sim_vx_m_s
		var dyn_state := {
			"ax_m_s2": clampf((_sim_vx_m_s - _sim_prev_vx_m_s) / maxf(1e-4, sub_dt), -25.0, 25.0),
			"current_lat_m_s": _sim_vy_m_s,
			"carried_tire_mass_kg": carried_tire_kg,
			"com_local_m": eff_com,
			"prev_duty_l": _sim_prev_duty_lr.x,
			"prev_duty_r": _sim_prev_duty_lr.y,
			"dt": sub_dt,
		}
		var dyn := RobotDynamics.wheel_commands_to_forces(
			eff_cfg, eff_v_cmd, eff_w_cmd, _sim_vx_m_s, _sim_w_rad_s, mu_eff, _hw_noise, dyn_state
		)
		_sim_last_drive_forces = dyn
		_sim_prev_duty_lr = Vector2(float(dyn.get("lagged_duty_l", 0.0)), float(dyn.get("lagged_duty_r", 0.0)))
		_sim_energy_mwh = RobotDynamics.step_energy_mwh(_sim_energy_mwh, float(dyn.get("power_w", 0.0)), sub_dt)
		_sim_thermal_delta_t_c = RobotDynamics.step_thermal_delta_c(
			_sim_thermal_delta_t_c,
			float(dyn.get("left_current_a", 0.0)),
			float(dyn.get("right_current_a", 0.0)),
			r_arm,
			sub_dt
		)

		var fwd_force := float(dyn.get("forward_force_n", 0.0))
		var yaw_torque := float(dyn.get("yaw_torque_nm", 0.0))
		var roll_n := eff_cfg.rolling_resistance_coeff * eff_mass * RobotConfig.G_MPS2 * tanh(_sim_vx_m_s / 0.03)
		if absf(eff_v_cmd) < 1e-4 and absf(_sim_vx_m_s) < 0.04:
			fwd_force -= _sim_vx_m_s * eff_mass * 16.0
		if absf(eff_w_cmd) < 1e-4 and absf(_sim_w_rad_s) < 0.08:
			yaw_torque -= _sim_w_rad_s * 0.25

		var max_lat_force := float(dyn.get("lat_cap_total_n", mu_eff * eff_cfg.driven_weight_fraction * eff_mass * RobotConfig.G_MPS2))
		var lat_force := clampf(-_sim_vy_m_s * eff_mass * 28.0, -max_lat_force, max_lat_force)

		var ax_m_s2 := (fwd_force - roll_n) / eff_mass + _sim_vy_m_s * _sim_w_rad_s
		var ay_m_s2 := lat_force / eff_mass - _sim_vx_m_s * _sim_w_rad_s
		var alpha_rad_s2 := yaw_torque / eff_inertia
		_sim_vx_m_s = (_sim_vx_m_s + ax_m_s2 * sub_dt) * maxf(0.0, 1.0 - 0.05 * sub_dt)
		_sim_vy_m_s = (_sim_vy_m_s + ay_m_s2 * sub_dt) * maxf(0.0, 1.0 - 0.05 * sub_dt)
		_sim_w_rad_s = (_sim_w_rad_s + alpha_rad_s2 * sub_dt) * maxf(0.0, 1.0 - 0.15 * sub_dt)

		# Slipped quadrature encoders matching RobotRig3D
		var omega_enc_l := float(dyn.get("omega_enc_l", 0.0))
		var omega_enc_r := float(dyn.get("omega_enc_r", 0.0))
		_sim_enc_accum.x += (omega_enc_l * sub_dt / TAU) * cpr_x1
		_sim_enc_accum.y += (omega_enc_r * sub_dt / TAU) * cpr_x1
		var new_cl := int(floor(_sim_enc_accum.x))
		var new_cr := int(floor(_sim_enc_accum.y))
		_sim_last_enc_delta += Vector2(float(new_cl - _sim_enc_counts.x), float(new_cr - _sim_enc_counts.y))
		_sim_enc_counts = Vector2i(new_cl, new_cr)

		# Integrate world pose
		var th_mid := _sim_pose_in.z + 0.5 * _sim_w_rad_s * sub_dt
		var c_m := cos(th_mid)
		var s_m := sin(th_mid)
		var vx_in_s := _sim_vx_m_s * RobotConfig.M_TO_IN
		var vy_in_s := _sim_vy_m_s * RobotConfig.M_TO_IN
		_sim_pose_in.x += (vx_in_s * c_m - vy_in_s * s_m) * sub_dt
		_sim_pose_in.y += (vx_in_s * s_m + vy_in_s * c_m) * sub_dt
		_sim_pose_in.z = SensorSuite.wrap_angle(_sim_pose_in.z + _sim_w_rad_s * sub_dt)

		# Resolve rigid-barrier sliding contact impulses
		for b in barriers:
			if not (b is Dictionary):
				continue
			var bd := b as Dictionary
			var mtv := _sat_robot_vs_aabb(_sim_pose_in, is_round, robot_r_in, robot_hl_in, robot_hw_in, bd)
			if mtv.z > 0.0:
				var nrm := Vector2(mtv.x, mtv.y)
				var b_kind := str(bd.get("kind", "wall"))
				var bx0 := float(bd.get("x0", 0.0))
				var bx1 := float(bd.get("x1", 96.0))
				if b_kind == "wall" and (bx1 <= 28.5 or (bx0 < 28.0 and bx1 > 28.0 and _sim_pose_in.x <= 28.0)):
					_sim_pit_wall_contact_tick = true
				else:
					_sim_wall_contact_tick = true
				_sim_pose_in.x += nrm.x * mtv.z
				_sim_pose_in.y += nrm.y * mtv.z
				_apply_world_sliding_impulse(nrm, eff_mass, eff_inertia, 0.25)

		# Resolve 2D friction-damped movable plush impulse displacement
		if not _sim_plush_live.is_empty():
			for pi in range(_sim_plush_live.size()):
				var po: Dictionary = _sim_plush_live[pi]
				var p_mtv := _sat_robot_vs_obb(_sim_pose_in, is_round, robot_r_in, robot_hl_in, robot_hw_in, po)
				if p_mtv.z > 0.0:
					_sim_vehicle_contact_tick = true
					var nrm_p := Vector2(p_mtv.x, p_mtv.y)  # points from plush to robot
					if _movable_plush:
						var inv_mr := 1.0 / eff_mass
						var inv_mp := 1.0 / eff_plush_mass
						var inv_sum := inv_mr + inv_mp
						var sep_r := p_mtv.z * (inv_mr / inv_sum)
						var sep_p := p_mtv.z * (inv_mp / inv_sum)
						_sim_pose_in.x += nrm_p.x * sep_r
						_sim_pose_in.y += nrm_p.y * sep_r
						po["cx_in"] = float(po.get("cx_in", 0.0)) - nrm_p.x * sep_p
						po["cy_in"] = float(po.get("cy_in", 0.0)) - nrm_p.y * sep_p
						_apply_plush_pair_impulse(nrm_p, eff_mass, eff_inertia, po, eff_plush_mass, eff_plush_mu)
					else:
						_sim_pose_in.x += nrm_p.x * p_mtv.z
						_sim_pose_in.y += nrm_p.y * p_mtv.z
						_apply_world_sliding_impulse(nrm_p, eff_mass, eff_inertia, 0.35)

			if _movable_plush:
				var decel_m_s2 := eff_plush_mu * RobotConfig.G_MPS2
				for po2 in _sim_plush_live:
					var pvx := float(po2.get("vx_m_s", 0.0))
					var pvy := float(po2.get("vy_m_s", 0.0))
					var pw := float(po2.get("w_rad_s", 0.0))
					if absf(pvx) > 1e-6 or absf(pvy) > 1e-6 or absf(pw) > 1e-6:
						po2["cx_in"] = float(po2.get("cx_in", 0.0)) + pvx * RobotConfig.M_TO_IN * sub_dt
						po2["cy_in"] = float(po2.get("cy_in", 0.0)) + pvy * RobotConfig.M_TO_IN * sub_dt
						po2["yaw_rad"] = SensorSuite.wrap_angle(float(po2.get("yaw_rad", 0.0)) + pw * sub_dt)
						var pspd := hypot(pvx, pvy)
						if pspd > 1e-6:
							var new_pspd := maxf(0.0, pspd - decel_m_s2 * sub_dt)
							var s_f := new_pspd / pspd
							po2["vx_m_s"] = pvx * s_f
							po2["vy_m_s"] = pvy * s_f
						var w_drop := (decel_m_s2 / 0.08) * sub_dt
						po2["w_rad_s"] = move_toward(pw, 0.0, w_drop)
						_clamp_plush_against_barriers(po2, barriers)

		_sim_lift_m = move_toward(_sim_lift_m, lift_target_m, 0.12 * sub_dt)
		_sim_gate_open = move_toward(_sim_gate_open, gate_target_open, 3.0 * sub_dt)

		# Virtual physical tire drop & intake alignment tolerance enforcement
		if physical_exchange:
			if _red_tire_carried:
				_sim_red_tire_pos_in = Vector2(_sim_pose_in.x, _sim_pose_in.y)
			if _phase == "EXCHANGE":
				if _exchange_subphase == "back_off_red" and _red_tire_carried:
					var pocket_off_r := minf(FORK_POCKET_OFFSET_IN, maxf(1.97, 0.5 * eff_cfg.chassis_length_in - 1.732))
					_sim_red_tire_pos_in = Vector2(_sim_pose_in.x, _sim_pose_in.y) + Vector2(cos(_sim_pose_in.z), sin(_sim_pose_in.z)) * pocket_off_r
				var al := evaluate_intake_alignment(_sim_pose_in, _sim_blue_tire_pos_in)
				if bool(al["aligned"]):
					_sim_blue_tire_in_intake = true
				elif _exchange_subphase in ["insert_mandrel", "close_gate", "lift_blue"] and _sim_blue_tire_in_intake and not bool(al.get("bare_floor_blocked", false)):
					_sim_blue_tire_in_intake = (float(al["lat_err_in"]) <= float(al["lat_tol_in"]) * 1.35)
				else:
					_sim_blue_tire_in_intake = false
				if _exchange_subphase == "lift_blue" and _sim_lift_m >= 0.035 and _sim_blue_tire_in_intake and _sim_virtual_exchange_success:
					_blue_tire_carried = true
			if _blue_tire_carried:
				_sim_blue_tire_pos_in = Vector2(_sim_pose_in.x, _sim_pose_in.y)

		_sim_prev_vx_m_s = prev_vx

	_sim_v_in_s = _sim_vx_m_s * RobotConfig.M_TO_IN


static func _sat_robot_vs_aabb(
	pose_in: Vector3,
	is_round: bool,
	radius_in: float,
	hl_in: float,
	hw_in: float,
	barrier: Dictionary
) -> Vector3:
	var bx0 := float(barrier.get("x0", 0.0))
	var by0 := float(barrier.get("y0", 0.0))
	var bx1 := float(barrier.get("x1", 0.0))
	var by1 := float(barrier.get("y1", 0.0))
	var ax0 := minf(bx0, bx1)
	var ax1 := maxf(bx0, bx1)
	var ay0 := minf(by0, by1)
	var ay1 := maxf(by0, by1)
	var dyaw := float(barrier.get("dyaw_rad", 0.0))
	if absf(dyaw) >= 1e-12:
		return _sat_robot_vs_obb_raw(
			pose_in,
			is_round,
			radius_in,
			hl_in,
			hw_in,
			0.5 * (ax0 + ax1),
			0.5 * (ay0 + ay1),
			0.5 * (ax1 - ax0),
			0.5 * (ay1 - ay0),
			dyaw
		)
	if is_round:
		if pose_in.x + radius_in <= ax0 or pose_in.x - radius_in >= ax1 or pose_in.y + radius_in <= ay0 or pose_in.y - radius_in >= ay1:
			return Vector3.ZERO
		var qx := clampf(pose_in.x, ax0, ax1)
		var qy := clampf(pose_in.y, ay0, ay1)
		var dx := pose_in.x - qx
		var dy := pose_in.y - qy
		var d2 := dx * dx + dy * dy
		if d2 >= radius_in * radius_in:
			return Vector3.ZERO
		if d2 > 1e-12:
			var d := sqrt(d2)
			return Vector3(dx / d, dy / d, radius_in - d)
		var dl := pose_in.x - ax0
		var dr := ax1 - pose_in.x
		var db := pose_in.y - ay0
		var dt := ay1 - pose_in.y
		var m := minf(minf(dl, dr), minf(db, dt))
		if m == dl: return Vector3(-1.0, 0.0, radius_in + dl)
		if m == dr: return Vector3(1.0, 0.0, radius_in + dr)
		if m == db: return Vector3(0.0, -1.0, radius_in + db)
		return Vector3(0.0, 1.0, radius_in + dt)
	var r_bound := hl_in + hw_in
	if pose_in.x + r_bound <= ax0 or pose_in.x - r_bound >= ax1 or pose_in.y + r_bound <= ay0 or pose_in.y - r_bound >= ay1:
		return Vector3.ZERO
	return _sat_robot_vs_obb_raw(
		pose_in,
		false,
		radius_in,
		hl_in,
		hw_in,
		0.5 * (ax0 + ax1),
		0.5 * (ay0 + ay1),
		0.5 * (ax1 - ax0),
		0.5 * (ay1 - ay0),
		0.0
	)


static func _sat_robot_vs_obb(
	pose_in: Vector3,
	is_round: bool,
	radius_in: float,
	hl_in: float,
	hw_in: float,
	obs: Dictionary
) -> Vector3:
	var ocx := float(obs.get("cx_in", obs.get("cx", 0.0)))
	var ocy := float(obs.get("cy_in", obs.get("cy", 0.0)))
	var o_hl := 0.5 * float(obs.get("length_in", 8.55))
	var o_hw := 0.5 * float(obs.get("width_in", 8.2))
	var oyaw := float(obs.get("yaw_rad", obs.get("yaw", 0.0)))
	return _sat_robot_vs_obb_raw(pose_in, is_round, radius_in, hl_in, hw_in, ocx, ocy, o_hl, o_hw, oyaw)


static func _sat_robot_vs_obb_raw(
	pose_in: Vector3,
	is_round: bool,
	radius_in: float,
	hl_in: float,
	hw_in: float,
	ocx: float,
	ocy: float,
	o_hl: float,
	o_hw: float,
	oyaw: float
) -> Vector3:
	var dx_c := pose_in.x - ocx
	var dy_c := pose_in.y - ocy
	var r_sum := (radius_in if is_round else (hl_in + hw_in)) + (o_hl + o_hw)
	if dx_c * dx_c + dy_c * dy_c >= r_sum * r_sum:
		return Vector3.ZERO
	var oc_x := Vector2(cos(oyaw), sin(oyaw))
	var oc_y := Vector2(-oc_x.y, oc_x.x)
	var delta := Vector2(dx_c, dy_c)

	if is_round:
		var lx := delta.dot(oc_x)
		var ly := delta.dot(oc_y)
		var qx := clampf(lx, -o_hl, o_hl)
		var ly_c := clampf(ly, -o_hw, o_hw)
		var dx := lx - qx
		var dy := ly - ly_c
		var d2 := dx * dx + dy * dy
		if d2 >= radius_in * radius_in:
			return Vector3.ZERO
		if d2 > 1e-12:
			var d := sqrt(d2)
			var n_world := oc_x * (dx / d) + oc_y * (dy / d)
			return Vector3(n_world.x, n_world.y, radius_in - d)
		return Vector3(oc_x.x, oc_x.y, radius_in + minf(o_hl - absf(lx), o_hw - absf(ly)))

	var rc_x := Vector2(cos(pose_in.z), sin(pose_in.z))
	var rc_y := Vector2(-rc_x.y, rc_x.x)
	var min_overlap := INF
	var best_ax_x := 0.0
	var best_ax_y := 0.0

	# Unrolled 4-axis SAT test (zero Array allocation)
	var ov0 := (hl_in + o_hl * absf(rc_x.dot(oc_x)) + o_hw * absf(rc_x.dot(oc_y))) - absf(delta.dot(rc_x))
	if ov0 <= 0.0:
		return Vector3.ZERO
	min_overlap = ov0
	var s0 := 1.0 if delta.dot(rc_x) >= 0.0 else -1.0
	best_ax_x = rc_x.x * s0
	best_ax_y = rc_x.y * s0

	var ov1 := (hw_in + o_hl * absf(rc_y.dot(oc_x)) + o_hw * absf(rc_y.dot(oc_y))) - absf(delta.dot(rc_y))
	if ov1 <= 0.0:
		return Vector3.ZERO
	if ov1 < min_overlap:
		min_overlap = ov1
		var s1 := 1.0 if delta.dot(rc_y) >= 0.0 else -1.0
		best_ax_x = rc_y.x * s1
		best_ax_y = rc_y.y * s1

	var d_ox := delta.dot(oc_x)
	var ov2 := (hl_in * absf(oc_x.dot(rc_x)) + hw_in * absf(oc_x.dot(rc_y)) + o_hl) - absf(d_ox)
	if ov2 <= 0.0:
		return Vector3.ZERO
	if ov2 < min_overlap:
		min_overlap = ov2
		var s2 := 1.0 if d_ox >= 0.0 else -1.0
		best_ax_x = oc_x.x * s2
		best_ax_y = oc_x.y * s2

	var d_oy := delta.dot(oc_y)
	var ov3 := (hl_in * absf(oc_y.dot(rc_x)) + hw_in * absf(oc_y.dot(rc_y)) + o_hw) - absf(d_oy)
	if ov3 <= 0.0:
		return Vector3.ZERO
	if ov3 < min_overlap:
		min_overlap = ov3
		var s3 := 1.0 if d_oy >= 0.0 else -1.0
		best_ax_x = oc_y.x * s3
		best_ax_y = oc_y.y * s3

	return Vector3(best_ax_x, best_ax_y, min_overlap)


func _apply_world_sliding_impulse(nrm: Vector2, eff_mass: float, eff_inertia: float, mu_slide: float) -> void:
	var c := cos(_sim_pose_in.z)
	var s := sin(_sim_pose_in.z)
	var vw := Vector2(_sim_vx_m_s * c - _sim_vy_m_s * s, _sim_vx_m_s * s + _sim_vy_m_s * c)
	var vn := vw.dot(nrm)
	if vn < 0.0:
		var tang := Vector2(-nrm.y, nrm.x)
		var vt := vw.dot(tang)
		var jn := -vn * eff_mass
		var jt := clampf(-vt * eff_mass * 0.5, -mu_slide * jn, mu_slide * jn)
		vw += (jn * nrm + jt * tang) / eff_mass
		_sim_vx_m_s = vw.x * c + vw.y * s
		_sim_vy_m_s = -vw.x * s + vw.y * c
		_sim_w_rad_s += (jt * 0.08) / eff_inertia


func _apply_plush_pair_impulse(
	nrm_p_to_r: Vector2,
	r_mass: float,
	r_inertia: float,
	po: Dictionary,
	p_mass: float,
	mu_p: float
) -> void:
	var c := cos(_sim_pose_in.z)
	var s := sin(_sim_pose_in.z)
	var vr := Vector2(_sim_vx_m_s * c - _sim_vy_m_s * s, _sim_vx_m_s * s + _sim_vy_m_s * c)
	var vp := Vector2(float(po.get("vx_m_s", 0.0)), float(po.get("vy_m_s", 0.0)))
	var v_rel := vr - vp
	var vn := v_rel.dot(nrm_p_to_r)
	if vn < 0.0:
		var inv_m := 1.0 / r_mass + 1.0 / p_mass
		var jn := -1.1 * vn / inv_m
		var tang := Vector2(-nrm_p_to_r.y, nrm_p_to_r.x)
		var vt := v_rel.dot(tang)
		var jt := clampf(-vt * 0.5 / inv_m, -mu_p * jn, mu_p * jn)
		var imp := jn * nrm_p_to_r + jt * tang
		vr += imp / r_mass
		vp -= imp / p_mass
		_sim_vx_m_s = vr.x * c + vr.y * s
		_sim_vy_m_s = -vr.x * s + vr.y * c
		po["vx_m_s"] = vp.x
		po["vy_m_s"] = vp.y
		var p_len_m := float(po.get("length_in", 5.0)) * RobotConfig.IN_TO_M
		var p_wid_m := float(po.get("width_in", 4.2)) * RobotConfig.IN_TO_M
		var p_inertia := maxf(1e-4, (1.0 / 12.0) * p_mass * (p_len_m * p_len_m + p_wid_m * p_wid_m))
		var r_arm := Vector2(float(po.get("cx_in", 0.0)) - _sim_pose_in.x, float(po.get("cy_in", 0.0)) - _sim_pose_in.y) * RobotConfig.IN_TO_M
		var torque_arm := r_arm.cross(-imp)
		po["w_rad_s"] = float(po.get("w_rad_s", 0.0)) + clampf(torque_arm / p_inertia, -8.0, 8.0)
		_sim_w_rad_s += clampf((r_arm.cross(imp)) / r_inertia * 0.25, -3.0, 3.0)


static func _clamp_plush_against_barriers(po: Dictionary, barriers: Array) -> void:
	var pcx := float(po.get("cx_in", 0.0))
	var pcy := float(po.get("cy_in", 0.0))
	var yaw := float(po.get("yaw_rad", 0.0))
	var hl := 0.5 * float(po.get("length_in", 5.0))
	var hw := 0.5 * float(po.get("width_in", 4.2))
	for b in barriers:
		if not (b is Dictionary):
			continue
		var mtv := _sat_robot_vs_aabb(Vector3(pcx, pcy, yaw), false, 0.0, hl, hw, b as Dictionary)
		if mtv.z > 0.0:
			pcx += mtv.x * mtv.z
			pcy += mtv.y * mtv.z
			var vn := float(po.get("vx_m_s", 0.0)) * mtv.x + float(po.get("vy_m_s", 0.0)) * mtv.y
			if vn < 0.0:
				po["vx_m_s"] = float(po.get("vx_m_s", 0.0)) - vn * mtv.x
				po["vy_m_s"] = float(po.get("vy_m_s", 0.0)) - vn * mtv.y
	po["cx_in"] = pcx
	po["cy_in"] = pcy


static func hypot(x: float, y: float) -> float:
	return sqrt(x * x + y * y)


func _start_match(kind: String) -> void:
	_t0 = _t
	_start_kind = kind
	_resolve_box()


func _resolve_box(nav_pose_opt: Variant = null) -> void:
	if _box_source == "tag":
		return
	var prev_box := _resolved_box
	var prev_src := _box_source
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
		if _is_zero_oracle_active():
			_resolved_box = 2
			_box_source = "zero_oracle_default"
		else:
			_resolved_box = _world.assigned_box if _world != null else 2
			_box_source = "world"
	if _resolved_box != prev_box or (_box_source == "tag" and prev_src != "tag"):
		_route_planner.rebuild_pit_routes_for_box()
		if (_phase in ["TO_PIT", "PARK"]) and _resolved_box != prev_box:
			_route_planner.to_pit_replanned = false
			_route_planner.to_pit_detour_active = false
			_route_done = false
			_pit_stage = "approach"
			var nav_p: Vector3 = (nav_pose_opt as Vector3) if (nav_pose_opt is Vector3) else (_ekf.get_pose_in() if _is_zero_oracle_active() else _sim_pose_in)
			var on_pit_side := nav_p.x < 26.5 or (nav_p.x < 28.5 and (nav_p.y < 15.5 or nav_p.y > 32.5))
			if on_pit_side:
				# Already west of or passing through the pit doorway: transfer along the open pit lane
				# instead of snapping back across pit_divider toward GATE (36.8, 24.0).
				var cg_res := _pit_corner_and_goal()
				var c_res: Vector2 = cg_res[0]
				var g_res: Vector2 = cg_res[1]
				var lane_x := MissionRoutePlanner.PIT_LANE_X
				var xfer_wps: Array = [Vector2(nav_p.x, nav_p.y)]
				if nav_p.x > lane_x + 1.2:
					var clear_y := nav_p.y
					if nav_p.y < 16.5 and nav_p.x >= 19.5:
						clear_y = minf(nav_p.y, 10.2)
					elif nav_p.y > 31.5 and nav_p.x >= 19.5:
						clear_y = maxf(nav_p.y, 38.2)
					if absf(clear_y - nav_p.y) > 0.4:
						xfer_wps.append(Vector2(nav_p.x, clear_y))
					xfer_wps.append(Vector2(lane_x, clear_y))
				elif nav_p.x < lane_x - 1.5:
					xfer_wps.append(Vector2(lane_x, nav_p.y))
				xfer_wps.append(c_res)
				xfer_wps.append(g_res)
				_routes[_phase] = RoutePath.new(MissionRoutePlanner.polyline(xfer_wps))
				_route_index = 0
				_pit_stage = "to_corner" if nav_p.x <= lane_x + 2.0 else "approach"
			elif _routes.has(_phase):
				var rp: RoutePath = _routes[_phase]
				if rp != null and not rp.pts.is_empty():
					_route_index = rp.nearest(nav_p.x, nav_p.y, 0, rp.pts.size())
			if _phase == "PARK":
				_park_tof_ema_count = 0
				_park_tof_confirm_streak = 0
				_park_tof_confirmed = false
				_park_stalled_box_s = 0.0


func _enter_stopped(reason: String) -> void:
	_stop_reason = reason
	_phase = "STOPPED"
	_events["stopped_%s" % reason] = _t


func _get_robot_footprint(pose_in: Vector3) -> PackedVector2Array:
	var shape := _cfg.chassis_shape if _cfg != null else "square"
	var w := _cfg.chassis_width_in if _cfg != null else 10.0
	var l := _cfg.chassis_length_in if _cfg != null else 10.0
	return SensorSuite.robot_footprint(pose_in, shape, w, l)


func _record_wall_and_vehicle_contacts(
	state: Dictionary,
	robot_poly: PackedVector2Array,
	plush_obstacles: Array,
	cur_pose: Vector3 = Vector3.ZERO
) -> void:
	if _laps >= 3 or _phase in ["WAIT_START", "SWITCH_HOLD", "PARK", "DONE", "STOPPED"]:
		return
	var lap_idx := clampi(_laps, 0, 2)
	var is_round := _cfg != null and _cfg.chassis_shape == "round"
	var r_rad := (0.5 * _cfg.chassis_width_in) if is_round else 0.0
	var r_min_x := INF
	var r_max_x := -INF
	var r_min_y := INF
	var r_max_y := -INF
	if is_round:
		r_min_x = cur_pose.x - r_rad
		r_max_x = cur_pose.x + r_rad
		r_min_y = cur_pose.y - r_rad
		r_max_y = cur_pose.y + r_rad
	else:
		for p in robot_poly:
			if p.x < r_min_x: r_min_x = p.x
			if p.x > r_max_x: r_max_x = p.x
			if p.y < r_min_y: r_min_y = p.y
			if p.y > r_max_y: r_max_y = p.y

	var wall_hit := bool(state.get("wall_contact", _sim_wall_contact_tick))
	var pit_wall_hit := bool(state.get("pit_wall_contact", _sim_pit_wall_contact_tick))
	if not state.has("wall_contact") and not wall_hit and not pit_wall_hit and _world != null:
		var phys_barriers := _world.get_physical_barriers_readonly()
		var phys_polys := _world.get_physical_barrier_polygons()
		for bi in range(phys_barriers.size()):
			var b: Dictionary = phys_barriers[bi]
			var bx0 := float(b.get("x0", 0.0))
			var bx1 := float(b.get("x1", 96.0))
			var by0 := float(b.get("y0", 0.0))
			var by1 := float(b.get("y1", 48.0))
			var b_poly: PackedVector2Array = phys_polys[bi] if bi < phys_polys.size() else SensorSuite.barrier_to_polygon(b)
			var dyaw := float(b.get("dyaw_rad", 0.0))
			if absf(dyaw) < 1e-12:
				if r_max_x < bx0 or r_min_x > bx1 or r_max_y < by0 or r_min_y > by1:
					continue
			else:
				var bmin_x := INF; var bmax_x := -INF; var bmin_y := INF; var bmax_y := -INF
				for bp in b_poly:
					if bp.x < bmin_x: bmin_x = bp.x
					if bp.x > bmax_x: bmax_x = bp.x
					if bp.y < bmin_y: bmin_y = bp.y
					if bp.y > bmax_y: bmax_y = bp.y
				if r_max_x < bmin_x or r_min_x > bmax_x or r_max_y < bmin_y or r_min_y > bmax_y:
					continue
			var hit_b := (SensorSuite.circle_polygon_distance(cur_pose.x, cur_pose.y, r_rad, b_poly) < 0.0) if is_round else (SensorSuite.polygon_separation(robot_poly, b_poly) < 0.0)
			if hit_b:
				var b_kind := str(b.get("kind", "wall"))
				if b_kind == "wall" and bx1 <= 28.5:
					pit_wall_hit = true
				elif b_kind == "wall" and bx0 < 28.0 and bx1 > 28.0 and r_max_x <= 28.0:
					pit_wall_hit = true
				else:
					wall_hit = true
	if wall_hit:
		_wall_contacts[lap_idx] += 1
	if pit_wall_hit:
		_pit_wall_contacts[lap_idx] += 1

	var veh_hit := bool(state.get("vehicle_contact", _sim_vehicle_contact_tick))
	if not state.has("vehicle_contact") and not veh_hit:
		var obs_polys_raw: Array[PackedVector2Array] = _get_cached_plush_polys_pair(plush_obstacles)["raw"]
		for oi in range(plush_obstacles.size()):
			var obs: Dictionary = plush_obstacles[oi]
			var ocx := float(obs.get("cx_in", 0.0))
			var ocy := float(obs.get("cy_in", 0.0))
			var orad := 0.5 * hypot(float(obs.get("length_in", 8.55)), float(obs.get("width_in", 8.2)))
			if r_max_x < ocx - orad or r_min_x > ocx + orad or r_max_y < ocy - orad or r_min_y > ocy + orad:
				continue
			var obs_poly: PackedVector2Array = obs_polys_raw[oi] if oi < obs_polys_raw.size() else SensorSuite.obstacle_to_polygon(obs)
			var hit_v := (SensorSuite.circle_polygon_distance(cur_pose.x, cur_pose.y, r_rad, obs_poly) < 0.0) if is_round else (SensorSuite.polygon_separation(robot_poly, obs_poly) < 0.0)
			if hit_v:
				veh_hit = true
				break
	if veh_hit:
		_vehicle_contacts[lap_idx] += 1
		_contact_cooldown_s = 1.5


func get_clearance_margins() -> Dictionary:
	return _telemetry_log.get_clearance_margins()


func _update_clearance_margins(robot_poly: PackedVector2Array, plush_obstacles: Array, cur_pose: Vector3 = Vector3.ZERO) -> void:
	var is_round := _cfg != null and _cfg.chassis_shape == "round"
	var r_rad := (0.5 * _cfg.chassis_width_in) if is_round else 0.0
	_telemetry_log.update_clearance_margins(robot_poly, plush_obstacles, _world, _phase, is_round, Vector2(cur_pose.x, cur_pose.y), r_rad)


static func _closest_point_on_segment(p: Vector2, a: Vector2, b: Vector2) -> Vector2:
	return _TelemetryLog.closest_point_on_segment(p, a, b)


static func _closest_points_polygons(poly_a: PackedVector2Array, poly_b: PackedVector2Array) -> Dictionary:
	return _TelemetryLog.closest_points_polygons(poly_a, poly_b)


func _update_physical_tires(state: Dictionary, pose_in: Vector3, dt: float = -1.0) -> void:
	var pass_phase := _phase if dt >= 0.0 else ""
	_exchange_sm.update_physical_tires(state, pose_in, _laps, _t, _events, pass_phase, dt, controller_mode == "manual_teleop")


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


func _park_front_tof_min_in() -> float:
	var best_center := INF
	var best_wide := INF
	var src_hits := _last_tof_hits
	if _is_zero_oracle_active():
		src_hits = _last_sensed_tof_hits if not _last_sensed_tof_hits.is_empty() else _project_tof_hits_for_ekf(_last_tof_hits, _ekf.get_pose_in())
	for h in src_hits:
		if bool(h.get("dropped", false)) or bool(h.get("is_vehicle", false)):
			continue
		var r := float(h.get("range_in", -1.0))
		if r < 0.0:
			continue
		var ang := absf(float(h.get("angle_local_rad", 0.0)))
		if ang <= 0.12:
			best_center = minf(best_center, r)
		if ang <= 0.38:
			best_wide = minf(best_wide, r)
	var chosen := best_center if not is_inf(best_center) else best_wide
	return -1.0 if is_inf(chosen) else chosen


func _zero_oracle_park_tof_check(pose_in: Vector3) -> Dictionary:
	var front_tof := _park_front_tof_min_in()
	var cos_west := cos(pose_in.z)
	var west_facing := cos_west <= -0.965
	var wall_x0 := _world.walls_inner_in.position.x if _world != null else 1.0
	var wall_y0 := _world.walls_inner_in.position.y if _world != null else 1.0
	var wall_y1 := (_world.walls_inner_in.position.y + _world.walls_inner_in.size.y) if _world != null else 47.0
	var suite_id := _cfg.sensor_suite_id if _cfg != null else "tof_5ray_plus_cam"
	var front_origin_x := 5.0
	for r_spec in _active_tof_rays(suite_id):
		if absf(float(r_spec.get("angle_rad", 99.0))) <= 0.12:
			front_origin_x = float(r_spec.get("forward_in", 5.0))
			break
	var ekf_wr := _active_ekf_wall_rays()
	var lat_south_off := absf(float(ekf_wr[2].get("lateral_in", 5.0))) if ekf_wr.size() > 2 else 5.0
	var lat_north_off := absf(float(ekf_wr[3].get("lateral_in", 5.0))) if ekf_wr.size() > 3 else 5.0
	var has_x := west_facing and front_tof >= 0.1 and front_tof <= 16.0
	var x_sensed := (wall_x0 + (front_origin_x + front_tof) * absf(cos_west)) if has_x else -1.0

	var d_fwd_l30 := -1.0
	var d_fwd_r30 := -1.0
	var d_south := -1.0
	var d_north := -1.0
	if _mlog_last_wall_tof.size() >= 4:
		for fi in range(2):
			var fv: Variant = _mlog_last_wall_tof[fi]
			if fv != null and (fv is float or fv is int):
				var fd := float(fv)
				if is_finite(fd) and fd >= 0.1 and fd < SensorSuite.MAX_RANGE_IN - 0.5:
					if fi == 0:
						d_fwd_l30 = fd
					else:
						d_fwd_r30 = fd
		var ds_v: Variant = _mlog_last_wall_tof[2]
		if ds_v != null and (ds_v is float or ds_v is int):
			var ds := float(ds_v)
			if is_finite(ds) and ds >= 0.1 and ds < SensorSuite.MAX_RANGE_IN - 0.5:
				d_south = ds
		var dn_v: Variant = _mlog_last_wall_tof[3]
		if dn_v != null and (dn_v is float or dn_v is int):
			var dn := float(dn_v)
			if is_finite(dn) and dn >= 0.1 and dn < SensorSuite.MAX_RANGE_IN - 0.5:
				d_north = dn

	# West-wall lower-bound guard: no west-facing ±30 deg ray can travel past the westernmost arena wall.
	# If a displaced plush/loose tire sits in the pit box directly ahead of the 0-deg ray while a ±30 deg ray
	# sees past it to the deeper west wall (> 0.90 in deeper, well above Gaussian ToF noise), use the deeper wall depth.
	if has_x and ekf_wr.size() >= 2:
		var sin_w := sin(pose_in.z)
		var eff_front_tof := front_tof
		for fi_w in range(2):
			var df_w := d_fwd_l30 if fi_w == 0 else d_fwd_r30
			if df_w >= 0.1 and df_w <= 16.0:
				var r_w: Dictionary = ekf_wr[fi_w]
				var r_fwd := float(r_w.get("forward_in", 5.0))
				var r_lat := float(r_w.get("lateral_in", 0.0))
				var r_ang := float(r_w.get("angle_rad", 0.0))
				var c_ray := cos(pose_in.z + r_ang)
				if c_ray < -0.5:
					var orig_x_off := -(r_fwd * cos_west - r_lat * sin_w)
					var x_ray := wall_x0 + orig_x_off + df_w * absf(c_ray)
					if x_ray <= 20.0 and x_ray > x_sensed + 0.90:
						x_sensed = x_ray
						eff_front_tof = maxf(eff_front_tof, (x_sensed - wall_x0) / maxf(0.5, absf(cos_west)) - front_origin_x)
		front_tof = eff_front_tof

	var box := _world.get_pit_box(_resolved_box) if _world != null else {"x0": wall_x0, "y0": 18.0, "x1": wall_x0 + 12.0, "y1": 30.0}
	var box_cy := 0.5 * (float(box.get("y0", 18.0)) + float(box.get("y1", 30.0)))
	var has_y := false
	var y_pair_ok := false
	var y_sensed := -1.0
	if west_facing:
		var y_from_south := (wall_y0 + (lat_south_off + d_south) * absf(cos_west)) if d_south >= 0.1 else -1.0
		var y_from_north := (wall_y1 - (lat_north_off + d_north) * absf(cos_west)) if d_north >= 0.1 else -1.0
		if y_from_south > 0.0 and y_from_north > 0.0 and absf(y_from_south - y_from_north) <= 3.0:
			y_sensed = 0.5 * (y_from_south + y_from_north)
			has_y = true
			y_pair_ok = true
		elif _i2c_enabled_cached and has_x and _i2c_fov_deg_cached > 1.0:
			# Under 20-deg I2C cone in corner Boxes 1 & 3, the far side-wall ray (~35 in) clips the west wall
			# at d_west_clip = (x_sensed - wall_x0) / sin(half_cone) (~28..32 in) while the near wall ray is unclipped.
			var sin_hc := sin(deg_to_rad(0.5 * _i2c_fov_deg_cached))
			var d_west_clip := (x_sensed - wall_x0) / maxf(0.05, sin_hc)
			if y_from_south > 0.0 and d_south <= 12.0 and (d_north < 0.0 or (d_north >= d_west_clip - 2.5 and d_north <= d_west_clip + 4.5)):
				y_sensed = y_from_south
				has_y = true
				y_pair_ok = (d_north >= d_west_clip - 2.5)
			elif y_from_north > 0.0 and d_north <= 12.0 and (d_south < 0.0 or (d_south >= d_west_clip - 2.5 and d_south <= d_west_clip + 4.5)):
				y_sensed = y_from_north
				has_y = true
				y_pair_ok = (d_south >= d_west_clip - 2.5)
		if not has_y and d_fwd_l30 >= 0.1 and d_fwd_l30 <= 4.8 and d_fwd_r30 >= 0.1 and d_fwd_r30 <= 4.8:
			# One side wall ray may be occluded by an arena obstacle (e.g. world_default); accept single unobstructed outer wall when it agrees with box & EKF
			var s_ok := y_from_south > 0.0 and absf(y_from_south - box_cy) <= 2.65 and absf(y_from_south - pose_in.y) <= 2.50
			var n_ok := y_from_north > 0.0 and absf(y_from_north - box_cy) <= 2.65 and absf(y_from_north - pose_in.y) <= 2.50
			if s_ok and n_ok:
				y_sensed = 0.5 * (y_from_south + y_from_north)
				has_y = true
			elif s_ok:
				y_sensed = y_from_south
				has_y = true
			elif n_ok:
				y_sensed = y_from_north
				has_y = true

	var sensed_overlap := 0.0
	if has_x and has_y:
		sensed_overlap = SensorSuite.overlap_fraction(_get_robot_footprint(Vector3(x_sensed, y_sensed, pose_in.z)), box)
	var y_ok := has_y and absf(y_sensed - box_cy) <= 2.65
	var wrong_box := y_pair_ok and absf(y_sensed - box_cy) > 4.5
	var front_deep := west_facing and front_tof >= 0.1 and front_tof <= 2.65
	var sensed_ov_ok := has_x and has_y and sensed_overlap >= 0.83
	var can_reloc := west_facing and has_x and y_pair_ok and pose_in.x <= 20.5 and absf(x_sensed - pose_in.x) <= 22.0 and absf(y_sensed - pose_in.y) <= 22.0
	return {
		"front_tof": front_tof,
		"front_deep": front_deep,
		"has_x": has_x,
		"x_sensed": x_sensed,
		"has_y": has_y,
		"y_sensed": y_sensed,
		"y_ok": y_ok,
		"sensed_overlap": sensed_overlap,
		"sensed_ov_ok": sensed_ov_ok,
		"wrong_box": wrong_box,
		"can_reloc": can_reloc,
		"wall_x0": wall_x0,
		"front_origin_x": front_origin_x,
	}


func _update_ekf_lines(pose_in: Vector3, dt: float = 1.0 / 120.0, active_contact: bool = false, contact_cooldown: bool = false) -> void:
	var outer: PackedVector2Array = _band_rings.get("outer", PackedVector2Array())
	var inner: PackedVector2Array = _band_rings.get("inner", PackedVector2Array())
	if outer.is_empty() or inner.is_empty():
		return
	var sample_pose := pose_in
	var scuff_on := _refl_enabled_cached
	if scuff_on and _refl_edge_jit_cached > 0.0:
		sample_pose = Vector3(
			pose_in.x + _sensor_rng.randf_range(-_refl_edge_jit_cached, _refl_edge_jit_cached),
			pose_in.y + _sensor_rng.randf_range(-_refl_edge_jit_cached, _refl_edge_jit_cached),
			pose_in.z
		)
	var refl_offsets := _active_reflectance_offsets()
	var bits := SensorSuite.reflectance_read(sample_pose, outer, inner, _cfg_chassis_length_in(), _cfg_chassis_width_in(), _cfg_chassis_shape())
	if scuff_on:
		bits = HardwareNoiseProfile.perturb_reflectance_bits(bits, _hw_noise, _sensor_rng)
	if not _has_prev_white:
		_last_white_bits = bits.duplicate()
		_refl_cand_bits = bits.duplicate()
		_refl_cand_streak.clear()
		for _i in range(bits.size()):
			_refl_cand_streak.append(0)
		_has_prev_white = true
		return
	var suppress_line_update := active_contact
	var damp_line_heading := active_contact or contact_cooldown
	if scuff_on:
		# Time-aware scuff debounce (~25 ms window: 3 frames at 120 Hz, 2 at 80 Hz, 1 at 20 Hz)
		# so 120 Hz single-frame scuff spikes are rejected without blinding 20 Hz / 80 Hz surrogates.
		var req_frames := clampi(int(roundf(0.025 / maxf(0.005, dt))), 1, 3)
		if _refl_cand_bits.size() != bits.size():
			_refl_cand_bits = bits.duplicate()
			_refl_cand_streak.clear()
			for _j in range(bits.size()):
				_refl_cand_streak.append(0)
		for k in range(bits.size()):
			if bits[k] == _last_white_bits[k]:
				_refl_cand_bits[k] = bits[k]
				_refl_cand_streak[k] = 0
			else:
				if bits[k] == _refl_cand_bits[k]:
					_refl_cand_streak[k] += 1
				else:
					_refl_cand_bits[k] = bits[k]
					_refl_cand_streak[k] = 1
				if _refl_cand_streak[k] >= req_frames:
					_last_white_bits[k] = bits[k]
					_refl_cand_streak[k] = 0
					if not suppress_line_update:
						_ekf.update_line_crossing(refl_offsets[k], bits[k], outer, inner, 1.8, damp_line_heading)
	else:
		for k in range(bits.size()):
			if bits[k] != _last_white_bits[k]:
				if not suppress_line_update:
					_ekf.update_line_crossing(refl_offsets[k], bits[k], outer, inner, 1.0, damp_line_heading)
		_last_white_bits = bits


func _update_ekf_ranges(
	pose_in: Vector3,
	tof_hits: Array[Dictionary],
	plush_obstacles: Array = [],
	active_contact: bool = false,
	veh_contact: bool = false,
	contact_cooldown: bool = false
) -> void:
	if _cfg != null and _cfg.tof_ray_count <= 0:
		return
	if _world == null:
		return
	var hw_active := _hw_active_cached
	var tof_sigma := EkfEstimator.TOF_RANGE_NOISE_IN
	if hw_active:
		if is_finite(_hw_tof_noise_cached) and _hw_tof_noise_cached > 0.0:
			tof_sigma = _hw_tof_noise_cached
	var i2c_on := _i2c_enabled_cached
	if i2c_on and not _i2c_tof_fresh:
		_mlog_last_wall_tof = _i2c_wall_cached_sample
		return

	var sensed_polys: Array[PackedVector2Array] = []
	var zero_oracle := _is_zero_oracle_active()
	var filter_sensed_occlusion := (controller_mode == "sensed_recovery" or zero_oracle) and _vmap != null and not _vmap.clusters.is_empty()
	if filter_sensed_occlusion:
		if _cached_sensed_polys_ver != _vmap._version:
			_cached_sensed_polys = SensorSuite.obstacles_to_polygons(_vmap.vehicles(), 0.75)
			_cached_sensed_polys_ver = _vmap._version
		sensed_polys = _cached_sensed_polys
	var ekf_pose_cur := _ekf.get_pose_in()
	var barriers_ver := _world.barriers_version

	var i2c_fov_deg := _i2c_fov_deg_cached if i2c_on else 0.0
	var i2c_sub_cnt := _i2c_sub_cnt_cached if i2c_on else 1

	var high_cov := _ekf.get_covariance_xy_trace() > 2.5
	var need_d_wall_pre := (filter_sensed_occlusion and not sensed_polys.is_empty()) or high_cov
	var eff_tof_sigma := tof_sigma
	var eff_max_h2 := 25.0 if (contact_cooldown or high_cov) else 400.0
	var suppress_head := active_contact
	var skip_wall_updates := veh_contact
	var attempted := 0
	var accepted := 0
	var recovery_samples: Array[Dictionary] = []

	for h in tof_hits:
		if bool(h.get("dropped", false)):
			continue
		var r := float(h.get("range_in", -1.0))
		if r < 0.0:
			continue
		var orig_local: Vector2 = h["origin_local_in"]
		var ang_local := float(h["angle_local_rad"])
		var d_wall_ekf := -1.0
		if need_d_wall_pre:
			var ro_w := SensorSuite.to_world(ekf_pose_cur, orig_local)
			var ra_w := ekf_pose_cur.z + ang_local
			d_wall_ekf = _ekf._ray_cast_barriers_fast(ro_w, ra_w, _world.barriers_in, SensorSuite.MAX_RANGE_IN, barriers_ver)
			if filter_sensed_occlusion and _is_ray_occluded_by_sensed_polys(ro_w, ra_w, r, d_wall_ekf, sensed_polys):
				continue
		# Skip ToF updates during active vehicle collision; during high covariance reject > 5.0 in outliers cleanly toward range_rejected streak
		if skip_wall_updates:
			continue
		recovery_samples.append({"origin_local_in": orig_local, "angle_local_rad": ang_local, "range_in": r})
		attempted += 1
		if high_cov and d_wall_ekf >= 0.0 and ((d_wall_ekf - r) > 2.5 or (r - d_wall_ekf) > 5.0):
			_ekf.range_rejected += 1
			continue
		if _ekf.update_range_wall(
			orig_local,
			ang_local,
			r,
			_world.barriers_in,
			eff_tof_sigma,
			EkfEstimator.TOF_GATE_SIGMA,
			SensorSuite.MAX_RANGE_IN,
			i2c_fov_deg,
			i2c_sub_cnt,
			eff_max_h2,
			suppress_head,
			barriers_ver
		):
			accepted += 1
	var eff_obs: Array = plush_obstacles if not plush_obstacles.is_empty() else (_layout.get_plush_obstacles() if _layout != null else [])
	var obs_polys: Array[PackedVector2Array] = _get_cached_plush_polys_pair(eff_obs)["valid"]
	var wall_tof_sample: Array = []
	var wall_noise_in := float(_hw_noise.get("tof_noise_in", 0.0)) if hw_active else 0.0
	var half_cone := deg_to_rad(0.5 * _i2c_fov_deg_cached)
	var sub_cnt := _i2c_sub_cnt_cached

	for wr in _active_ekf_wall_rays():
		var local_orig := Vector2(float(wr["forward_in"]), float(wr["lateral_in"]))
		var ang_local := float(wr["angle_rad"])
		var world_orig := SensorSuite.to_world(pose_in, local_orig)
		var world_ang := pose_in.z + ang_local
		var d := -1.0
		var inc_deg := 0.0
		if i2c_on:
			var min_d := INF
			var min_inc := 0.0
			for si in range(sub_cnt):
				var frac := 0.0 if sub_cnt == 1 else (-1.0 + 2.0 * float(si) / float(sub_cnt - 1))
				var hit_info := _ray_cast_phys_env(world_orig, world_ang + frac * half_cone, obs_polys, SensorSuite.MAX_RANGE_IN, true)
				var sd := float(hit_info["dist"])
				if sd >= 0.0 and sd < min_d:
					min_d = sd
					min_inc = float(hit_info["incidence_deg"])
			d = -1.0 if is_inf(min_d) else min_d
			inc_deg = min_inc
		elif hw_active:
			var hit_hw := _ray_cast_phys_env(world_orig, world_ang, obs_polys, SensorSuite.MAX_RANGE_IN, true)
			d = float(hit_hw["dist"])
			inc_deg = float(hit_hw["incidence_deg"])
		else:
			var hit_nom := _ray_cast_phys_env(world_orig, world_ang, obs_polys, SensorSuite.MAX_RANGE_IN, false)
			d = float(hit_nom["dist"])

		var eff_d := d
		if hw_active:
			if eff_d < 0.0:
				wall_tof_sample.append(null)
				continue
			var drop_p := HardwareNoiseProfile.oblique_tof_dropout_prob(inc_deg, _hw_noise)
			if drop_p > 0.0 and _sensor_rng.randf() < drop_p:
				wall_tof_sample.append(null)
				continue
			if wall_noise_in > 0.0:
				eff_d = maxf(0.0, eff_d + _sensor_rng.randfn(0.0, wall_noise_in))
			wall_tof_sample.append(snappedf(eff_d, 0.001))
		else:
			wall_tof_sample.append(snappedf(eff_d, 0.001) if eff_d >= 0.0 else null)

		if eff_d >= 0.0:
			var d_wall_w := -1.0
			if need_d_wall_pre:
				var ro_ww := SensorSuite.to_world(ekf_pose_cur, local_orig)
				var ra_ww := ekf_pose_cur.z + ang_local
				d_wall_w = _ekf._ray_cast_barriers_fast(ro_ww, ra_ww, _world.barriers_in, SensorSuite.MAX_RANGE_IN, barriers_ver)
				if filter_sensed_occlusion and _is_ray_occluded_by_sensed_polys(ro_ww, ra_ww, eff_d, d_wall_w, sensed_polys):
					continue
			if skip_wall_updates:
				continue
			recovery_samples.append({"origin_local_in": local_orig, "angle_local_rad": ang_local, "range_in": eff_d})
			attempted += 1
			if high_cov and d_wall_w >= 0.0 and ((d_wall_w - eff_d) > 2.5 or (eff_d - d_wall_w) > 5.0):
				_ekf.range_rejected += 1
				continue
			if _ekf.update_range_wall(
				local_orig,
				ang_local,
				eff_d,
				_world.barriers_in,
				eff_tof_sigma,
				EkfEstimator.TOF_GATE_SIGMA,
				SensorSuite.MAX_RANGE_IN,
				i2c_fov_deg,
				i2c_sub_cnt,
				eff_max_h2,
				suppress_head,
				barriers_ver
			):
				accepted += 1
	_mlog_last_wall_tof = wall_tof_sample
	_i2c_wall_cached_sample = wall_tof_sample

	var rejected_cnt := attempted - accepted
	if accepted >= 2 or (accepted == 1 and rejected_cnt < 2):
		_ekf_range_reject_streak = 0
	elif accepted <= 1 and rejected_cnt >= 2 and not active_contact:
		_ekf_range_reject_streak += 1
		var need_streak := 5 if i2c_on else 10
		if _ekf_range_reject_streak >= need_streak and recovery_samples.size() >= 4:
			var rec_res := _ekf.recover_yaw_from_tof_rays(
				recovery_samples,
				_world.barriers_in,
				SensorSuite.MAX_RANGE_IN,
				i2c_fov_deg,
				i2c_sub_cnt,
				barriers_ver
			)
			if bool(rec_res.get("applied", false)):
				_ekf_range_reject_streak = 0
				if zero_oracle and _vmap != null:
					var rec_pose := _ekf.get_pose_in()
					_vmap.prune_ray_cleared(_project_tof_hits_for_ekf(tof_hits, rec_pose), 2, rec_pose)
			else:
				_ekf_range_reject_streak = 0


func _is_ray_occluded_by_sensed_polys(
	ro_w: Vector2,
	ra_w: float,
	measured_r: float,
	d_wall_ekf: float,
	sensed_polys: Array[PackedVector2Array]
) -> bool:
	if sensed_polys.is_empty():
		return false
	var d_sensed := SensorSuite.ray_cast_polygons(ro_w, ra_w, sensed_polys, SensorSuite.MAX_RANGE_IN)
	if d_sensed >= 0.0 and d_sensed <= measured_r + 2.5 and (d_wall_ekf < 0.0 or d_sensed < d_wall_ekf - 1.5):
		return true
	# When the sensor origin lies inside the 0.75 in padded sensed obstacle polygon,
	# ray_cast_polygons hits the far exit face (> measured_r + 2.5). Check the measured
	# hit point directly so close-range obstacle hits cannot leak into EKF wall updates.
	if d_wall_ekf < 0.0 or measured_r < d_wall_ekf - 5.0:
		var hit_pt := ro_w + measured_r * Vector2(cos(ra_w), sin(ra_w))
		for sp in sensed_polys:
			if SensorSuite.point_in_convex(ro_w, sp) and SensorSuite.point_in_convex(hit_pt, sp):
				return true
	return false


func _get_cached_plush_polys_pair(obstacles: Array) -> Dictionary:
	var n := obstacles.size()
	if n == 0:
		_cached_plush_sig.clear()
		_cached_plush_polys_raw.clear()
		_cached_plush_polys_valid.clear()
		_cached_cam_plush_sig.clear()
		_cached_cam_flag_pose = Vector2(NAN, NAN)
		return {"raw": ([] as Array[PackedVector2Array]), "valid": ([] as Array[PackedVector2Array])}
	var all_obb := true
	var sig_match := (_cached_plush_sig.size() == n * 5) and (_cached_plush_polys_raw.size() == n)
	for i in range(n):
		var obs: Variant = obstacles[i]
		if not (obs is Dictionary):
			all_obb = false
			sig_match = false
			break
		var d := obs as Dictionary
		if d.has("x0") or str(d.get("kind", "")) == "human_disc" or (d.has("radius_in") and float(d.get("radius_in", 0.0)) > 0.0):
			all_obb = false
			sig_match = false
			break
		if sig_match:
			var base := i * 5
			if (
				float(d.get("cx_in", d.get("cx", 0.0))) != _cached_plush_sig[base]
				or float(d.get("cy_in", d.get("cy", 0.0))) != _cached_plush_sig[base + 1]
				or float(d.get("yaw_rad", d.get("yaw", 0.0))) != _cached_plush_sig[base + 2]
				or float(d.get("length_in", 8.55)) != _cached_plush_sig[base + 3]
				or float(d.get("width_in", 8.2)) != _cached_plush_sig[base + 4]
			):
				sig_match = false
	if sig_match:
		return {"raw": _cached_plush_polys_raw, "valid": _cached_plush_polys_valid}

	var raw_polys: Array[PackedVector2Array] = []
	var valid_polys: Array[PackedVector2Array] = []
	var new_sig := PackedFloat64Array()
	if all_obb:
		new_sig.resize(n * 5)
	for i in range(n):
		var obs: Variant = obstacles[i]
		if all_obb:
			var d := obs as Dictionary
			var base := i * 5
			new_sig[base] = float(d.get("cx_in", d.get("cx", 0.0)))
			new_sig[base + 1] = float(d.get("cy_in", d.get("cy", 0.0)))
			new_sig[base + 2] = float(d.get("yaw_rad", d.get("yaw", 0.0)))
			new_sig[base + 3] = float(d.get("length_in", 8.55))
			new_sig[base + 4] = float(d.get("width_in", 8.2))
		var poly := SensorSuite.obstacle_to_polygon(obs)
		raw_polys.append(poly)
		if poly.size() >= 3:
			valid_polys.append(poly)
	if all_obb:
		_cached_plush_sig = new_sig
		_cached_plush_polys_raw = raw_polys
		_cached_plush_polys_valid = valid_polys
	else:
		_cached_plush_sig.clear()
		_cached_plush_polys_raw.clear()
		_cached_plush_polys_valid.clear()
	return {"raw": raw_polys, "valid": valid_polys}


func _ray_cast_phys_env(
	origin: Vector2,
	angle_rad: float,
	obs_polys: Array[PackedVector2Array],
	max_range_in: float,
	need_incidence: bool
) -> Dictionary:
	var use_g02 := (_world != null and _world.g02_tolerance_in > 0.0)
	var raycaster: EkfEstimator = _phys_ray_ekf if use_g02 else _ekf
	var phys_barriers := _world.get_physical_barriers_readonly() if use_g02 else _world.barriers_in
	var best_d := raycaster._ray_cast_barriers_fast(origin, angle_rad, phys_barriers, max_range_in, _world.barriers_version if _world != null else -1)
	var best_inc := 0.0
	if need_incidence and best_d >= 0.0:
		var u := Vector2(cos(angle_rad), sin(angle_rad))
		var cos_i := clampf(absf(u.x * raycaster._last_hit_nx + u.y * raycaster._last_hit_ny), 0.0, 1.0)
		best_inc = rad_to_deg(acos(cos_i))
	if not obs_polys.is_empty():
		var obs_lim := best_d if best_d >= 0.0 else max_range_in
		if need_incidence:
			var obs_hit := _ray_cast_polys_with_incidence(origin, angle_rad, obs_polys, obs_lim)
			var d_o := float(obs_hit["dist"])
			if d_o >= 0.0 and (best_d < 0.0 or d_o < best_d):
				best_d = d_o
				best_inc = float(obs_hit["incidence_deg"])
		else:
			var d_o := SensorSuite.ray_cast_polygons(origin, angle_rad, obs_polys, obs_lim)
			if d_o >= 0.0 and (best_d < 0.0 or d_o < best_d):
				best_d = d_o
	return {"dist": best_d, "incidence_deg": best_inc}


static func _ray_cast_polys_with_incidence(
	origin: Vector2,
	angle_rad: float,
	polygons: Array[PackedVector2Array],
	max_range_in: float
) -> Dictionary:
	if not is_finite(origin.x) or not is_finite(origin.y) or not is_finite(angle_rad):
		return {"dist": -1.0, "incidence_deg": 0.0}
	var dx := cos(angle_rad)
	var dy := sin(angle_rad)
	var best := INF
	var best_cos := 1.0
	for poly in polygons:
		var n := poly.size()
		if n < 2:
			continue
		for i in range(n):
			var a := poly[i]
			var b := poly[(i + 1) % n]
			var ex := b.x - a.x
			var ey := b.y - a.y
			var den := dx * ey - dy * ex
			if absf(den) < 1e-12:
				continue
			var t := ((a.x - origin.x) * ey - (a.y - origin.y) * ex) / den
			var u := ((a.x - origin.x) * dy - (a.y - origin.y) * dx) / den
			if t >= 0.0 and u >= 0.0 and u <= 1.0 and t < best:
				best = t
				var elen := sqrt(ex * ex + ey * ey)
				if elen > 1e-12:
					var nx := ey / elen
					var ny := -ex / elen
					best_cos = clampf(absf(dx * nx + dy * ny), 0.0, 1.0)
	if is_inf(best) or best > max_range_in:
		return {"dist": -1.0, "incidence_deg": 0.0}
	return {"dist": best, "incidence_deg": rad_to_deg(acos(best_cos))}


func get_mission_log_count() -> int:
	return _telemetry_log.get_mission_log_count()


func export_mission_log_jsonl() -> String:
	return _telemetry_log.export_jsonl(_sim_pose_in, preset_id, _route_planner.lap_length_in)


static func _is_finite_number(val: Variant) -> bool:
	var t := typeof(val)
	if t != TYPE_FLOAT and t != TYPE_INT:
		return false
	return is_finite(float(val))
