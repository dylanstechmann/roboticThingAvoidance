extends SceneTree

# Lightweight headless live-physics (Jolt 120 Hz) sweep & E04 DOE runner.
# Bypasses main.tscn/Main/HudController overhead while preserving exact 120 Hz
# ArenaBuilder + RobotRig3D + MissionController Jolt physics parity.
#
# Usage (from repository root):
#   GODOT_BIN="$(bash arena_sim/tools/install_godot.sh --print-bin)"
#   "$GODOT_BIN" --headless --fixed-fps 10 --path ./arena_sim/project \
#     --script "$(pwd)/arena_sim/tools/live_mission_sweep.gd" -- --seed=100 --world=world-ccw-line-sq-adv-align

const FIXED_DT := 1.0 / 120.0
const AUTO_FLAG_RAISE_S := 0.15
const FORK_GRID_DY_MM := [0.0, -6.5, 6.5, -10.0, 10.0, -19.0, 19.0, -25.4, 25.4]
const FORK_GRID_YAW_DEG := [0.0, -10.0, 10.0]
const FORK_GRID_SETTLE_TICKS := 120
const DRIVE_PHASES: Array[String] = ["ENTER", "LAP", "TO_PIT", "EXIT_PIT", "PARK"]
const E04_CELLS: Array[Dictionary] = [
	{"cell": "L9-1", "lat_mm": -12.7, "lon_mm": -12.7, "yaw_deg": -10.0, "repeats": [1, 2, 3, 4, 5]},
	{"cell": "L9-2", "lat_mm": -12.7, "lon_mm": 0.0, "yaw_deg": 0.0, "repeats": [1, 2, 3, 4, 5]},
	{"cell": "L9-3", "lat_mm": -12.7, "lon_mm": 12.7, "yaw_deg": 10.0, "repeats": [1, 2, 3, 4, 5]},
	{"cell": "L9-4", "lat_mm": 0.0, "lon_mm": -12.7, "yaw_deg": 0.0, "repeats": [1, 2, 3, 4, 5]},
	{"cell": "L9-5", "lat_mm": 0.0, "lon_mm": 0.0, "yaw_deg": 10.0, "repeats": [1, 2, 3, 4, 5]},
	{"cell": "L9-6", "lat_mm": 0.0, "lon_mm": 12.7, "yaw_deg": -10.0, "repeats": [1, 2, 3, 4, 5]},
	{"cell": "L9-7", "lat_mm": 12.7, "lon_mm": -12.7, "yaw_deg": 10.0, "repeats": [1, 2, 3, 4, 5]},
	{"cell": "L9-8", "lat_mm": 12.7, "lon_mm": 0.0, "yaw_deg": -10.0, "repeats": [1, 2, 3, 4, 5]},
	{"cell": "L9-9", "lat_mm": 12.7, "lon_mm": 12.7, "yaw_deg": 0.0, "repeats": [1, 2, 3, 4, 5]},
	{"cell": "nominal", "lat_mm": 0.0, "lon_mm": 0.0, "yaw_deg": 0.0, "repeats": [6, 7, 8, 9, 10]},
]

var _sweep_viewport: SubViewport = null
var _sweep_root: Node3D = null
var _sweep_ready: bool = false
var _catalog: ArenaCatalog = null
var _asset_library: AssetLibrary = null
var _world: RulesetWorld = null
var _robot_cfg: RobotConfig = null
var _layout: ArenaLayoutModel = null
var _arena_builder: ArenaBuilder = null
var _robot_rig: RobotRig3D = null
var _mission: MissionController = null

var _sim_time_s: float = 0.0
var _sim_ticks: int = 0
var _tire_contact_settle_ticks: int = 0
var _last_mission_out: Dictionary = {}
var _hardware_noise_realized: Dictionary = {}
var _prev_flag_up: bool = false
var _prev_parked: bool = false
var _prev_victory_flag: bool = false
var _physical_exchange: bool = true
var _movable_plush: bool = true

var _frames: int = 0
var _seed: int = 100
var _seeds_list: Array[int] = []
var _seed_idx: int = 0
var _need_apply_seed: bool = true
var _world_id: String = "world-ccw-line-sq-adv-align"
var _divider_variant: String = ""
var _wall_thickness_in: float = -1.0
var _controller_mode: String = "classical"
var _chassis_id: String = ""
var _mechanism_id: String = ""
var _motor_id: String = ""
var _wheel_id: String = ""
var _sensor_suite_id: String = ""
var _track_mm: float = -1.0
var _obstacle_preset: String = "single_plush"
var _policy_path: String = ""
var _policy_json: String = ""
var _noise_profile: String = "nominal"
var _pit_fixture_enabled: bool = true
var _tire_mass_g: float = 78.0
var _tire_ground_mu: float = 0.65
var _g02_tolerance_in: float = 0.0
var _quadrant_reading_mode: String = "offsets"
var _apriltag_mount_variant: String = "pit_post"
var _realistic_i2c_tof: bool = false
var _reflectance_scuff_dropout: bool = false
var _sensed_rl_enabled: bool = false
var _start_trigger_mode: String = "flag_raise"
var _pico2_firmware_loop_enabled: bool = false
var _trace_contacts: bool = false
var _trace_exchange: bool = false
var _fork_grid: bool = false
var _fork_grid_trials: Array[Dictionary] = []
var _physics_only: bool = true
var _prev_exch_sub: String = ""
var _prev_exch_phase: String = ""
var _prev_blue_revoked: bool = false
var _trace_rail_samples: Dictionary = {}
var _trace_rail_frames: Array[int] = [0, 0, 0]
var _trace_rail_probe_frames: Array[int] = [0, 0, 0]
var _trace_exchange_flags: Dictionary = {}
var _trace_pre_exchange_walls: int = 0
var _trace_stall_s: float = 0.0
var _trace_max_tilt_deg: float = 0.0

var _e04_doe: bool = false
var _e04_concept: String = "fork_and_54mm_gate_rails_14mm"
var _e04_pit_fixture: bool = true
var _e04_tire_mass_g: float = 78.0
var _e04_tire_mu: float = 0.65
var _e04_trials: Array[Dictionary] = []
var _e04_idx: int = 0
var _e04_initialized: bool = false
var _e04_phase: String = "settle"
var _e04_phase_t: float = 0.0
var _e04_trial_t: float = 0.0
var _e04_nominal_tire_in: Vector2 = Vector2(5.5, 22.0)
var _e04_approach_dir: Vector2 = Vector2(-1.0, 0.0)
var _e04_robot_yaw: float = PI
var _e04_acquired: bool = false
var _e04_retained: bool = false
var _e04_released: bool = false
var _e04_bailout_clean: bool = false

var _has_prev_sample: bool = false
var _last_sample_pos: Vector2 = Vector2.ZERO
var _cur_still_s: float = 0.0
var _longest_still_s: float = 0.0
var _prev_wall_contact: bool = false
var _prev_vehicle_contact: bool = false
var _fast_eval_mode: bool = true


func _initialize() -> void:
	Engine.physics_ticks_per_second = 120
	Engine.max_physics_steps_per_frame = 64
	Engine.time_scale = 1.0

	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--seed="):
			_seed = int(arg.substr(7))
		elif arg.begins_with("--seeds="):
			var raw_seeds := arg.substr(8).strip_edges()
			for tok in raw_seeds.split(","):
				var clean := tok.strip_edges()
				if not clean.is_empty():
					_seeds_list.append(int(clean))
		elif arg.begins_with("--world="):
			_world_id = arg.substr(8).strip_edges()
		elif arg.begins_with("--divider="):
			_divider_variant = arg.substr(10).strip_edges()
		elif arg.begins_with("--wall-in="):
			_wall_thickness_in = float(arg.substr(10))
		elif arg.begins_with("--fast-eval="):
			var fe := arg.substr(12).strip_edges().to_lower()
			_fast_eval_mode = not (fe in ["0", "false", "no", "off"])
		elif arg.begins_with("--mode="):
			_controller_mode = arg.substr(7).strip_edges()
		elif arg.begins_with("--chassis="):
			_chassis_id = arg.substr(10).strip_edges()
		elif arg.begins_with("--mechanism="):
			_mechanism_id = arg.substr(12).strip_edges()
		elif arg.begins_with("--motor="):
			_motor_id = arg.substr(8).strip_edges()
		elif arg.begins_with("--wheel="):
			_wheel_id = arg.substr(8).strip_edges()
		elif arg.begins_with("--sensor-suite="):
			_sensor_suite_id = arg.substr(15).strip_edges()
		elif arg.begins_with("--track-mm="):
			_track_mm = float(arg.substr(11))
		elif arg.begins_with("--obstacle-preset="):
			_obstacle_preset = arg.substr(18).strip_edges()
		elif arg.begins_with("--policy="):
			_policy_path = arg.substr(9).strip_edges()
		elif arg.begins_with("--noise-profile="):
			_noise_profile = arg.substr(16).strip_edges()
		elif arg.begins_with("--pit-fixture="):
			var pfv := arg.substr(14).strip_edges().to_lower()
			_pit_fixture_enabled = (pfv == "true" or pfv == "1" or pfv == "yes")
		elif arg.begins_with("--tire-mass-g="):
			_tire_mass_g = float(arg.substr(14))
		elif arg.begins_with("--tire-mu="):
			_tire_ground_mu = float(arg.substr(10))
		elif arg.begins_with("--g02-tol="):
			_g02_tolerance_in = float(arg.substr(10))
		elif arg.begins_with("--quadrant="):
			_quadrant_reading_mode = arg.substr(11).strip_edges().to_lower()
		elif arg.begins_with("--tag-mount="):
			_apriltag_mount_variant = arg.substr(12).strip_edges().to_lower()
		elif arg.begins_with("--realistic-i2c-tof="):
			var rtv := arg.substr(20).strip_edges().to_lower()
			_realistic_i2c_tof = (rtv == "true" or rtv == "1" or rtv == "yes")
		elif arg.begins_with("--reflectance-scuff="):
			var rsv := arg.substr(20).strip_edges().to_lower()
			_reflectance_scuff_dropout = (rsv == "true" or rsv == "1" or rsv == "yes")
		elif arg.begins_with("--sensed-rl="):
			var srv := arg.substr(12).strip_edges().to_lower()
			_sensed_rl_enabled = (srv == "true" or srv == "1" or srv == "yes")
		elif arg.begins_with("--start-trigger="):
			_start_trigger_mode = arg.substr(16).strip_edges().to_lower()
		elif arg.begins_with("--pico2-loop="):
			var p2v := arg.substr(13).strip_edges().to_lower()
			_pico2_firmware_loop_enabled = (p2v == "true" or p2v == "1" or p2v == "yes")
		elif arg == "--trace-contacts":
			_trace_contacts = true
		elif arg == "--fork-offset-grid":
			_fork_grid = true
		elif arg == "--trace-exchange":
			_trace_exchange = true
		elif arg == "--with-visuals":
			_physics_only = false
		elif arg == "--physics-only":
			_physics_only = true
		elif arg == "--e04-doe":
			_e04_doe = true
		elif arg.begins_with("--e04-concept="):
			_e04_concept = arg.substr(14).strip_edges()
		elif arg.begins_with("--e04-pit-fixture="):
			var pv := arg.substr(18).strip_edges().to_lower()
			_e04_pit_fixture = (pv == "true" or pv == "1" or pv == "yes")
		elif arg.begins_with("--e04-tire-mass-g="):
			_e04_tire_mass_g = float(arg.substr(18))
		elif arg.begins_with("--e04-tire-mu="):
			_e04_tire_mu = float(arg.substr(14))

	if _fork_grid:
		_seeds_list.clear()
		for dy in FORK_GRID_DY_MM:
			for yaw in FORK_GRID_YAW_DEG:
				_fork_grid_trials.append({"dx_mm": 0.0, "dy_mm": dy, "yaw_deg": yaw, "rails": true})
				_seeds_list.append(_seed)
		# Lateral offsets alone can still overlap one rail. Overshoot the end
		# longitudinally to sample floor support with the fixture still present.
		for dy in [-25.4, 25.4]:
			for yaw in FORK_GRID_YAW_DEG:
				_fork_grid_trials.append({"dx_mm": 92.0, "dy_mm": dy, "yaw_deg": yaw, "rails": true})
				_seeds_list.append(_seed)
		_fork_grid_trials.append({"dx_mm": 0.0, "dy_mm": 0.0, "yaw_deg": 0.0, "rails": false})
		_seeds_list.append(_seed)
		_controller_mode = "sensed_recovery"
		_mechanism_id = "fork_and_54mm_gate"
		_track_mm = 202.0
		_g02_tolerance_in = 0.0
		_trace_exchange = true
	if _seeds_list.is_empty():
		_seeds_list.append(_seed)
	_seed_idx = 0
	_seed = _seeds_list[0]

	if _e04_doe:
		_build_e04_trials()

	if not _policy_path.is_empty():
		_policy_json = FileAccess.get_file_as_string(_policy_path)
		if _policy_json.is_empty():
			printerr("ERROR: failed to read policy file: %s" % _policy_path)
			quit(1)
			return

	_catalog = ArenaCatalog.load_default()
	if _catalog == null or not _catalog.is_valid():
		printerr("ERROR: failed to load ArenaCatalog")
		quit(1)
		return

	_asset_library = AssetLibrary.new()
	_asset_library.set_visual_tier("tier0")
	_sweep_ready = true


func _recreate_sweep_nodes() -> void:
	if _robot_rig != null and is_instance_valid(_robot_rig):
		if _robot_rig.get_parent() != null:
			_robot_rig.get_parent().remove_child(_robot_rig)
		_robot_rig.free()
	_robot_rig = null

	if _arena_builder != null and is_instance_valid(_arena_builder):
		if _arena_builder.get_parent() != null:
			_arena_builder.get_parent().remove_child(_arena_builder)
		_arena_builder.free()
	_arena_builder = null

	if _sweep_root != null and is_instance_valid(_sweep_root):
		if _sweep_root.get_parent() != null:
			_sweep_root.get_parent().remove_child(_sweep_root)
		_sweep_root.free()
	_sweep_root = null

	if _sweep_viewport != null and is_instance_valid(_sweep_viewport):
		if _sweep_viewport.get_parent() != null:
			_sweep_viewport.get_parent().remove_child(_sweep_viewport)
		_sweep_viewport.free()
	_sweep_viewport = null

	# Give each seed an isolated SubViewport + own_world_3d so Jolt's Space/BodyID
	# sequence counters and BroadPhaseQuadTree start completely fresh per seed.
	_sweep_viewport = SubViewport.new()
	_sweep_viewport.name = "SweepViewport"
	_sweep_viewport.own_world_3d = true
	_sweep_viewport.render_target_update_mode = SubViewport.UPDATE_DISABLED
	root.add_child(_sweep_viewport)

	_sweep_root = Node3D.new()
	_sweep_root.name = "SweepRoot"
	_sweep_viewport.add_child(_sweep_root)

	_mission = MissionController.new()

	_arena_builder = ArenaBuilder.new()
	_arena_builder.name = "ArenaBuilder"
	_arena_builder.auto_build_on_ready = false
	_arena_builder.physics_only = _physics_only
	_arena_builder.set_asset_library(_asset_library)
	_sweep_root.add_child(_arena_builder)

	_robot_rig = RobotRig3D.new()
	_robot_rig.name = "RobotRig3D"
	_robot_rig.auto_build_on_ready = false
	_robot_rig.physics_only = _physics_only
	_robot_rig.set_asset_library(_asset_library)
	_sweep_root.add_child(_robot_rig)


func _build_e04_trials() -> void:
	_e04_trials.clear()
	for spec in E04_CELLS:
		var reps: Array = spec["repeats"]
		for rep in reps:
			_e04_trials.append({
				"cell": str(spec["cell"]),
				"lat_mm": float(spec["lat_mm"]),
				"lon_mm": float(spec["lon_mm"]),
				"yaw_deg": float(spec["yaw_deg"]),
				"repeat": int(rep),
			})
	_e04_idx = 0


func _apply_sweep_config(seed_val: int, world_opts: Dictionary = {}) -> bool:
	if not _catalog.has_world(_world_id):
		printerr("ERROR: Unknown world_id '%s'" % _world_id)
		return false

	var eff_div := _divider_variant if not _divider_variant.is_empty() else "cad_1x1"
	var eff_wall := _wall_thickness_in if _wall_thickness_in > 0.0 else 1.0
	var eff_preset := _obstacle_preset.strip_edges().to_lower()
	if eff_preset.is_empty():
		eff_preset = "single_plush"
	if not (eff_preset in RulesetWorld.VALID_OBSTACLE_PRESETS):
		printerr("ERROR: Unknown obstacle_preset '%s'" % eff_preset)
		return false

	var norm_noise := "nominal"
	if not _noise_profile.is_empty():
		if not HardwareNoiseProfile.is_valid_profile(_noise_profile):
			printerr("ERROR: Unknown hardware noise profile '%s'" % _noise_profile)
			return false
		norm_noise = HardwareNoiseProfile.normalize_profile_id(_noise_profile)

	var candidate_cfg := RobotConfig.default_config(_catalog)
	var patch := {}
	if not _chassis_id.is_empty():
		patch["chassis_id"] = _chassis_id
	if not _mechanism_id.is_empty():
		patch["mechanism_id"] = _mechanism_id
	if not _motor_id.is_empty():
		patch["motor_id"] = _motor_id
	if not _wheel_id.is_empty():
		patch["wheel_id"] = _wheel_id
	if not _sensor_suite_id.is_empty():
		patch["sensor_suite_id"] = _sensor_suite_id
	if _track_mm > 0.0:
		patch["track_mm"] = _track_mm
	if not patch.is_empty():
		var pres := candidate_cfg.apply_patch(patch)
		if not bool(pres.get("ok", false)):
			printerr("ERROR: apply_patch(%s) failed: %s" % [str(patch), str(pres.get("error", ""))])
			return false

	_recreate_sweep_nodes()
	_last_mission_out = {}
	_hardware_noise_realized = {}

	var eff_ctrl := _controller_mode if not _controller_mode.is_empty() else "classical"
	if not _policy_json.is_empty():
		var lres := _mission.load_custom_policy_json(_policy_json)
		if not bool(lres.get("ok", false)):
			printerr("ERROR: load_custom_policy_json failed: %s" % str(lres.get("error", "")))
			return false
		eff_ctrl = "custom_rl_policy"
	elif not (eff_ctrl in MissionController.VALID_MODES):
		printerr("ERROR: Unknown controller mode '%s'" % eff_ctrl)
		return false

	var eff_world_opts := {
		"pit_fixture_enabled": _pit_fixture_enabled,
		"tire_mass_g": _tire_mass_g,
		"tire_ground_mu": _tire_ground_mu,
		"g02_tolerance_in": _g02_tolerance_in,
		"quadrant_reading_mode": _quadrant_reading_mode,
		"apriltag_mount_variant": _apriltag_mount_variant,
	}
	for k in world_opts.keys():
		eff_world_opts[k] = world_opts[k]

	var next_world := RulesetWorld.build(_catalog, _world_id, eff_div, eff_wall, seed_val, eff_preset, eff_world_opts)
	if next_world == null:
		printerr("ERROR: Failed to build world '%s'" % _world_id)
		return false

	_world = next_world
	if _fork_grid:
		_world.assigned_box = 2
	_layout = ArenaLayoutModel.from_world(_world)
	_robot_cfg = candidate_cfg
	_controller_mode = eff_ctrl

	var init_flag_up := MissionController.compute_auto_flag_up(0.0, _start_trigger_mode, AUTO_FLAG_RAISE_S)
	_sim_time_s = 0.0
	_sim_ticks = 0
	_prev_flag_up = init_flag_up
	_prev_parked = false
	_prev_victory_flag = false

	var start_c := Vector2(19.479, 39.0)
	if _world.start_box_in.has("center_in"):
		start_c = _world.start_box_in["center_in"]
	var spawn_pose := Vector3(start_c.x, start_c.y, 0.0)
	if _fork_grid:
		# A single west-facing staging start for every tire pose.
		spawn_pose = Vector3(17.75, 24.75, PI)

	_hardware_noise_realized = HardwareNoiseProfile.sample_realization(norm_noise, _world.seed, {
		"realistic_i2c_tof": _realistic_i2c_tof,
		"reflectance_scuff_dropout": _reflectance_scuff_dropout,
	})

	_arena_builder.set_start_flag_up(init_flag_up)
	_arena_builder.rebuild_arena(_world, _layout, _movable_plush, _physical_exchange)
	if not bool(_hardware_noise_realized.get("is_nominal", true)):
		_arena_builder.apply_plush_noise(
			float(_hardware_noise_realized.get("plush_mass_scale", 1.0)),
			float(_hardware_noise_realized.get("plush_friction_scale", 1.0))
		)
	_tire_contact_settle_ticks = 4

	_robot_rig.set_arena_refs(_arena_builder)
	_robot_rig.set_hardware_noise(_hardware_noise_realized)
	var surf_y := _arena_builder.get_arena_surface_y()
	_robot_rig.rebuild_from_config(_robot_cfg, spawn_pose, surf_y)
	_robot_rig.set_victory_flag_up(false)

	if _fork_grid:
		var tire: RigidBody3D = _arena_builder.get_blue_tire()
		var trial := _fork_grid_trials[_seed_idx]
		var tire_at := tire.global_position + Vector3(float(trial["dx_mm"]) * 0.001, 0.0, -float(trial["dy_mm"]) * 0.001)
		_teleport_rigid_body(tire, Transform3D(Basis(Vector3.UP, deg_to_rad(float(trial["yaw_deg"]))), tire_at))
	elif _physical_exchange:
		_arena_builder.seat_red_tire_on_robot(_robot_rig)

	_mission.reset(_world, _robot_cfg, _layout, {
		"controller_mode": _controller_mode,
		"physical_exchange": _physical_exchange,
		"contact_aware_lanes": true,
		"pit_align_entry": true,
		"catalog": _catalog,
		"hardware_noise": _hardware_noise_realized,
		"sensed_rl_enabled": _sensed_rl_enabled,
		"start_trigger_mode": _start_trigger_mode,
		"pico2_firmware_loop_enabled": _pico2_firmware_loop_enabled,
		"fast_eval_mode": _fast_eval_mode,
	})
	_last_mission_out = _mission.step({
		"sim_time_s": 0.0,
		"pose_in": spawn_pose,
		"flag_up": init_flag_up,
	}, 0.0)

	_reset_per_seed_tracking()
	return true


func _reset_per_seed_tracking() -> void:
	_has_prev_sample = false
	_last_sample_pos = Vector2.ZERO
	_cur_still_s = 0.0
	_longest_still_s = 0.0
	_prev_wall_contact = false
	_prev_vehicle_contact = false
	_prev_exch_sub = ""
	_prev_exch_phase = ""
	_prev_blue_revoked = false
	_trace_rail_samples.clear()
	_trace_rail_frames = [0, 0, 0]
	_trace_rail_probe_frames = [0, 0, 0]
	_trace_exchange_flags.clear()
	_trace_pre_exchange_walls = 0
	_trace_stall_s = 0.0
	_trace_max_tilt_deg = 0.0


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


func _setup_e04_bench() -> bool:
	var ok := _apply_sweep_config(100, {
		"pit_fixture_enabled": _e04_pit_fixture,
		"tire_mass_g": _e04_tire_mass_g,
		"tire_ground_mu": _e04_tire_mu,
	})
	if not ok:
		return false
	var red_b: RigidBody3D = _arena_builder.get_red_tire()
	if red_b != null and is_instance_valid(red_b):
		var surf_y: float = _arena_builder.get_arena_surface_y()
		var park_pos := ArenaBuilder.arena_in_to_world(90.0, 42.0, 1.0, surf_y)
		_teleport_rigid_body(red_b, Transform3D(Basis.IDENTITY, park_pos))
		red_b.freeze_mode = RigidBody3D.FREEZE_MODE_STATIC
		red_b.freeze = true
	var box: Dictionary = _world.get_pit_box(2) if _world != null else {"x0": 1.0, "y0": 18.0, "x1": 13.0, "y1": 30.0}
	var box_cy := 0.5 * (float(box.get("y0", 18.0)) + float(box.get("y1", 30.0)))
	_e04_nominal_tire_in = Vector2(float(box.get("x0", 1.0)) + 4.5, box_cy - 2.0)
	_e04_initialized = true
	_e04_idx = 0
	_start_e04_trial()
	return true


func _e04_mech_id() -> String:
	if not _mechanism_id.is_empty():
		return _mechanism_id
	if _robot_cfg != null:
		return str(_robot_cfg.mechanism_id)
	return "fork_and_54mm_gate"


func _start_e04_trial() -> void:
	var tr: Dictionary = _e04_trials[_e04_idx]
	var cell := str(tr["cell"])
	var lat_mm := float(tr["lat_mm"])
	var lon_mm := float(tr["lon_mm"])
	var yaw_deg := float(tr["yaw_deg"])
	var rep := int(tr["repeat"])

	var rng := RandomNumberGenerator.new()
	rng.seed = int((_e04_concept + ":" + cell + ":" + str(rep)).hash())
	var j_lat_mm := rng.randf_range(-0.5, 0.5)
	var j_lon_mm := rng.randf_range(-0.5, 0.5)
	var j_yaw_deg := rng.randf_range(-0.3, 0.3)
	var tire_spin := rng.randf_range(0.0, TAU)

	var surf_y: float = _arena_builder.get_arena_surface_y()
	var blue_z_m := (ArenaBuilder.RAIL_HEIGHT_M if _e04_pit_fixture else 0.0) + 0.5 * ArenaBuilder.TIRE_THICKNESS_M + 0.0004
	var tire_x_in := _e04_nominal_tire_in.x + (lon_mm + j_lon_mm) / 25.4
	var tire_y_in := _e04_nominal_tire_in.y + (lat_mm + j_lat_mm) / 25.4
	var blue_b: RigidBody3D = _arena_builder.get_blue_tire()
	if blue_b != null and is_instance_valid(blue_b):
		blue_b.freeze = false
		var b_pos := ArenaBuilder.arena_in_to_world(tire_x_in, tire_y_in, blue_z_m * ArenaBuilder.M_TO_IN, surf_y)
		_teleport_rigid_body(blue_b, Transform3D(Basis(Vector3.UP, tire_spin), b_pos))

	_e04_robot_yaw = SensorSuite.wrap_angle(PI + deg_to_rad(yaw_deg + j_yaw_deg))
	_e04_approach_dir = Vector2(cos(_e04_robot_yaw), sin(_e04_robot_yaw))
	var start_xy := _e04_nominal_tire_in - _e04_approach_dir * 6.5
	var r_pos := ArenaBuilder.arena_in_to_world(start_xy.x, start_xy.y, 0.0, surf_y)
	var r_xf := Transform3D(Basis(Vector3.UP, _e04_robot_yaw), r_pos)
	_teleport_rigid_body(_robot_rig, r_xf)

	var mech := _e04_mech_id()
	var init_lift := RobotRig3D.FORK_CARRY_LIFT_M if mech == "bore_mandrel_fork" else (0.0 if mech == "beveled_wedge_roller_scoop" else 0.004)
	var init_gate := 1.0 if mech == "bore_mandrel_fork" else (0.82 if mech == "beveled_wedge_roller_scoop" else 1.0)
	_robot_rig._current_lift_m = init_lift
	_robot_rig._current_gate_open = init_gate
	_robot_rig._lift_stalled = false
	_robot_rig._gate_stalled = false
	_robot_rig._prev_duty_lr = Vector2.ZERO
	_robot_rig._prev_v_m_s = 0.0
	_robot_rig.apply_drive_command(0.0, 0.0, init_lift, init_gate, 0.0)
	_robot_rig._sync_mechanism_transforms(true)

	_e04_phase = "settle"
	_e04_phase_t = 0.0
	_e04_trial_t = 0.0
	_e04_acquired = false
	_e04_retained = false
	_e04_released = false
	_e04_bailout_clean = false


func _step_e04_physics(delta: float) -> bool:
	if not _e04_initialized:
		if not _setup_e04_bench():
			_cleanup_and_quit(1)
		return false

	var dt := FIXED_DT if is_equal_approx(delta, FIXED_DT) else clampf(delta, 1.0 / 240.0, 0.02)
	_e04_phase_t += dt
	_e04_trial_t += dt

	var rig := _robot_rig
	var blue_b: RigidBody3D = _arena_builder.get_blue_tire()
	var surf_y: float = _arena_builder.get_arena_surface_y()
	var mech := _e04_mech_id()
	var init_lift := RobotRig3D.FORK_CARRY_LIFT_M if mech == "bore_mandrel_fork" else (0.0 if mech == "beveled_wedge_roller_scoop" else 0.004)
	var init_gate := 1.0 if mech == "bore_mandrel_fork" else (0.82 if mech == "beveled_wedge_roller_scoop" else 1.0)
	var pocket_off_in := rig._pocket_x_m() * ArenaBuilder.M_TO_IN

	var v_cmd := 0.0
	var w_cmd := 0.0
	var lift_target := init_lift
	var gate_target := init_gate

	var blue_h_m := 0.0
	var dist_pocket_m := 99.0
	var blue_arena := Vector3.ZERO
	if blue_b != null and is_instance_valid(blue_b):
		var bp := blue_b.global_position
		blue_h_m = bp.y - surf_y - 0.5 * ArenaBuilder.TIRE_THICKNESS_M
		var pocket_pos := rig.get_tire_pocket_transform().origin
		dist_pocket_m = Vector2(bp.x - pocket_pos.x, bp.z - pocket_pos.z).length()
		blue_arena = ArenaBuilder.world_to_arena_in(bp, surf_y)

	if _e04_phase == "settle":
		if _e04_phase_t >= 0.08:
			_e04_phase = "approach"
			_e04_phase_t = 0.0
	elif _e04_phase == "approach":
		var pose := rig.get_pose_in()
		var seat_extra_in := 0.0 if mech == "bore_mandrel_fork" else (0.55 if mech == "beveled_wedge_roller_scoop" else 0.30)
		var target_xy := _e04_nominal_tire_in - _e04_approach_dir * (pocket_off_in - seat_extra_in)
		var remaining := (target_xy - Vector2(pose.x, pose.y)).dot(_e04_approach_dir)
		var herr := SensorSuite.wrap_angle(_e04_robot_yaw - pose.z)
		v_cmd = clampf(0.16 + 0.06 * remaining, 0.14, 0.28)
		w_cmd = clampf(2.0 * herr, -0.5, 0.5)
		var early_seated := (mech == "beveled_wedge_roller_scoop") and (dist_pocket_m <= 0.018) and (_e04_phase_t >= 0.35)
		if remaining <= 0.08 or early_seated or _e04_phase_t >= 1.80:
			_e04_phase = "capture"
			_e04_phase_t = 0.0
	elif _e04_phase == "capture":
		v_cmd = 0.0
		w_cmd = 0.0
		if mech == "bore_mandrel_fork":
			if _e04_phase_t < 0.42:
				lift_target = 0.002
				gate_target = 1.0
			elif _e04_phase_t < 0.80:
				lift_target = 0.002
				gate_target = 0.0
			else:
				lift_target = RobotRig3D.FORK_CARRY_LIFT_M
				gate_target = 0.0
		else:
			if _e04_phase_t < 0.36:
				lift_target = init_lift
				gate_target = 0.0
			else:
				lift_target = RobotRig3D.FORK_CARRY_LIFT_M
				gate_target = 0.0
		var cap_done_t := 1.25 if mech == "bore_mandrel_fork" else 0.85
		if _e04_phase_t >= cap_done_t:
			var lifted_min := 0.022 if _e04_pit_fixture else 0.012
			_e04_acquired = (blue_h_m >= lifted_min) and (dist_pocket_m <= 0.052)
			_e04_phase = "shake" if _e04_acquired else "bailout"
			_e04_phase_t = 0.0
	elif _e04_phase == "shake":
		lift_target = RobotRig3D.FORK_CARRY_LIFT_M
		gate_target = 0.0
		if _e04_phase_t < 0.35:
			v_cmd = 0.65
		elif _e04_phase_t < 0.55:
			v_cmd = 0.40
			w_cmd = 0.85
		elif _e04_phase_t < 0.75:
			v_cmd = 0.40
			w_cmd = -0.85
		elif _e04_phase_t < 0.95:
			v_cmd = -0.50
		else:
			v_cmd = 0.0
		if _e04_phase_t >= 1.05:
			var ret_min := 0.020 if _e04_pit_fixture else 0.010
			_e04_retained = (blue_h_m >= ret_min) and (dist_pocket_m <= 0.060)
			_e04_phase = "release"
			_e04_phase_t = 0.0
	elif _e04_phase == "release":
		if mech == "bore_mandrel_fork":
			# Inverted overhead mandrel: lower to floor -> retract radial shoes & settle -> lift vertically clear of bore -> reverse
			if _e04_phase_t < 0.45:
				lift_target = 0.0
				gate_target = 0.0
				v_cmd = 0.0
			elif _e04_phase_t < 0.88:
				lift_target = 0.0
				gate_target = 1.0
				v_cmd = 0.0
			elif _e04_phase_t < 1.35:
				lift_target = RobotRig3D.FORK_CARRY_LIFT_M
				gate_target = 1.0
				v_cmd = 0.0
			else:
				lift_target = RobotRig3D.FORK_CARRY_LIFT_M
				gate_target = 1.0
				v_cmd = -0.35
		else:
			lift_target = 0.0
			gate_target = 1.0
			if _e04_phase_t < 0.50:
				v_cmd = 0.0
			else:
				v_cmd = -0.35
		var rel_done_t := 1.95 if mech == "bore_mandrel_fork" else 1.15
		if _e04_phase_t >= rel_done_t:
			var box: Dictionary = _world.get_pit_box(2) if _world != null else {"x0": 1.0, "y0": 18.0, "x1": 13.0, "y1": 30.0}
			var in_box := (
				blue_arena.x >= float(box.get("x0", 1.0))
				and blue_arena.x <= float(box.get("x1", 13.0))
				and blue_arena.y >= float(box.get("y0", 18.0))
				and blue_arena.y <= float(box.get("y1", 30.0))
			)
			var ground_max := (ArenaBuilder.RAIL_HEIGHT_M + 0.006) if _e04_pit_fixture else 0.006
			_e04_released = in_box and (blue_h_m <= ground_max) and (dist_pocket_m >= 0.042)
			_e04_phase = "bailout"
			_e04_phase_t = 0.0
	elif _e04_phase == "bailout":
		v_cmd = 0.0
		w_cmd = 0.0
		lift_target = RobotRig3D.FORK_CARRY_LIFT_M
		gate_target = 0.0
		if _e04_phase_t >= 0.45:
			_e04_bailout_clean = (
				not rig._lift_stalled
				and not rig._gate_stalled
				and absf(rig._current_lift_m - RobotRig3D.FORK_CARRY_LIFT_M) < 0.008
				and absf(rig._current_gate_open) < 0.08
			)
			var tr: Dictionary = _e04_trials[_e04_idx]
			print(
				"E04_RESULT concept=%s cell=%s lat_mm=%.1f lon_mm=%.1f yaw_deg=%.1f repeat=%d acquired=%s retained=%s released=%s bailout_clean=%s cycle_time_s=%.2f"
				% [
					_e04_concept,
					str(tr["cell"]),
					float(tr["lat_mm"]),
					float(tr["lon_mm"]),
					float(tr["yaw_deg"]),
					int(tr["repeat"]),
					"true" if _e04_acquired else "false",
					"true" if _e04_retained else "false",
					"true" if _e04_released else "false",
					"true" if _e04_bailout_clean else "false",
					_e04_trial_t,
				]
			)
			_e04_idx += 1
			if _e04_idx >= _e04_trials.size():
				_cleanup_and_quit(0)
				return false
			_start_e04_trial()
			return false

	rig.apply_drive_command(v_cmd, w_cmd, lift_target, gate_target, dt)
	return false


func _physics_process(delta: float) -> bool:
	if not _sweep_ready:
		return false
	if _e04_doe:
		_frames += 1
		return _step_e04_physics(delta)

	if _need_apply_seed:
		_need_apply_seed = false
		_seed = _seeds_list[_seed_idx]
		if _fork_grid:
			_pit_fixture_enabled = bool(_fork_grid_trials[_seed_idx]["rails"])
		if not _apply_sweep_config(_seed):
			_cleanup_and_quit(1)
			return false

	_frames += 1
	_sim_ticks += 1
	_sim_time_s += FIXED_DT

	var flag_up := MissionController.compute_auto_flag_up(_sim_time_s, _start_trigger_mode, AUTO_FLAG_RAISE_S)
	if flag_up != _prev_flag_up:
		_prev_flag_up = flag_up
		_arena_builder.set_start_flag_up(flag_up)

	var snap := _robot_rig.get_state_snapshot()
	if _fork_grid:
		if _sim_ticks <= FORK_GRID_SETTLE_TICKS:
			if _sim_ticks >= 24:
				_trace_settled_rail_support()
			_robot_rig.apply_drive_command(0.0, 0.0, 0.004, 1.0, FIXED_DT)
			return false
		if _sim_ticks == FORK_GRID_SETTLE_TICKS + 1:
			var spawn: Vector3 = snap["pose_in"]
			_mission._ekf.init_pose(spawn, 0.25, 0.25, 0.03)
			_mission._phase = "EXCHANGE"
			_mission._resolved_box = _world.assigned_box
			_mission._box_source = "tag"
			_mission._laps = 2
			_mission._red_tire_carried = false
			_mission._exchange_started_s = _sim_time_s
			_mission._exchange_subphase = "stage_blue"
			_mission._exchange_sm.exchange_attempt = 1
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
		"fork_tine_touch": bool(snap.get("fork_tine_touch", false)),
		"gate_touch": bool(snap.get("gate_touch", false)),
		"blue_tire_source_box": int(snap.get("blue_tire_source_box", 0)),
		"encoder_delta": snap.get("encoder_delta", Vector2.ZERO),
		"sim_time_s": _sim_time_s,
		"flag_up": flag_up,
		"plush_obstacles_live": _arena_builder.get_live_plush_obstacles(),
	}

	if _tire_contact_settle_ticks > 0:
		_tire_contact_settle_ticks -= 1
	if _tire_contact_settle_ticks <= 0 and not (_mission._phase in ["WAIT_START", "SWITCH_HOLD"]):
		state_dict["red_tire_carried"] = bool(snap.get("red_tire_carried", false))
		state_dict["blue_tire_carried"] = bool(snap.get("blue_tire_carried", false))

	var previous_v_cmd := float(_last_mission_out.get("v_cmd", 0.0)) if _trace_exchange else 0.0
	_last_mission_out = _mission.step(state_dict, FIXED_DT)
	_robot_rig.apply_drive_command(
		float(_last_mission_out.get("v_cmd", 0.0)),
		float(_last_mission_out.get("w_cmd", 0.0)),
		float(_last_mission_out.get("lift_target_m", 0.0)),
		float(_last_mission_out.get("gate_target_open", 0.0)),
		FIXED_DT
	)
	var cur_vf := bool(_mission._flag_servo_up)
	if cur_vf != _prev_victory_flag:
		_prev_victory_flag = cur_vf
		_robot_rig.set_victory_flag_up(cur_vf)
	var cur_parked := bool(_mission._parked)
	if cur_parked != _prev_parked:
		_prev_parked = cur_parked
		_arena_builder.set_active_pit_box_parked(cur_parked)

	var pose: Vector3 = snap.get("pose_in", Vector3.ZERO)

	if _trace_contacts:
		var cur_wc := bool(snap.get("wall_contact", false))
		var cur_vc := bool(snap.get("vehicle_contact", false))
		if cur_wc and not _prev_wall_contact:
			print(
				"HOTSPOT seed=%d kind=wall t=%.2f lap=%d phase=%s x=%.2f y=%.2f yaw_deg=%.1f"
				% [_seed, _sim_time_s, int(_mission._laps), str(_mission._phase), pose.x, pose.y, rad_to_deg(pose.z)]
			)
		if cur_vc and not _prev_vehicle_contact:
			print(
				"HOTSPOT seed=%d kind=vehicle t=%.2f lap=%d phase=%s x=%.2f y=%.2f yaw_deg=%.1f"
				% [_seed, _sim_time_s, int(_mission._laps), str(_mission._phase), pose.x, pose.y, rad_to_deg(pose.z)]
			)
		_prev_wall_contact = cur_wc
		_prev_vehicle_contact = cur_vc

	if _trace_exchange:
		_trace_exchange_tick(snap, pose, previous_v_cmd)
		var cur_sub := str(_mission._exchange_subphase)
		var cur_phase := str(_mission._phase)
		var cur_rev := bool(_mission._blue_revoked)
		if cur_phase == "EXCHANGE" and (cur_sub != _prev_exch_sub or _sim_ticks % 12 == 0):
			var bt: Vector2 = snap.get("blue_tire_pos_in", Vector2.ZERO)
			var rt: Vector2 = snap.get("red_tire_pos_in", Vector2.ZERO)
			var lb := SensorSuite.to_local(pose, bt)
			var b_cols: Array[String] = []
			var bt_node: RigidBody3D = _arena_builder.get_blue_tire()
			if bt_node != null and is_instance_valid(bt_node):
				for cb in bt_node.get_colliding_bodies():
					if is_instance_valid(cb):
						b_cols.append(cb.name)
			print(
				"EXCH seed=%d t=%.2f sub=%s pose=(%.2f,%.2f,%.1fdeg) bt=(%.2f,%.2f,h=%.3f) rt=(%.2f,%.2f) lb=(%.2f,%.2f) lift=%.3f gate=%.2f in=%s car=%s bcol=%s"
				% [
					_seed,
					_sim_time_s,
					cur_sub,
					pose.x,
					pose.y,
					rad_to_deg(pose.z),
					bt.x,
					bt.y,
					float(snap.get("blue_tire_height_m", 0.0)),
					rt.x,
					rt.y,
					lb.x,
					lb.y,
					float(snap.get("lift_height_m", 0.0)),
					float(snap.get("gate_open", 0.0)),
					str(bool(snap.get("blue_tire_in_intake", false))),
					str(bool(snap.get("blue_tire_carried", false))),
					str(b_cols),
				]
			)
		if cur_rev and not _prev_blue_revoked:
			print(
				"BLUE_REVOKED seed=%d t=%.2f phase=%s pose=(%.2f,%.2f,%.1fdeg) b_h=%.3f b_c=%s"
				% [
					_seed,
					_sim_time_s,
					cur_phase,
					pose.x,
					pose.y,
					rad_to_deg(pose.z),
					float(snap.get("blue_tire_height_m", 0.0)),
					str(bool(snap.get("blue_tire_contact", false))),
				]
			)
		_prev_exch_sub = cur_sub
		_prev_exch_phase = cur_phase
		_prev_blue_revoked = cur_rev

	if _fork_grid and _mission._phase != "EXCHANGE":
		var result := _fork_grid_trials[_seed_idx].duplicate()
		result.merge({
			"case": _seed_idx, "seed": _seed, "exchange_result": _mission._exchange_result,
			"acquired": bool(snap.get("blue_tire_carried", false)) and _mission._exchange_result == "done",
			"rail_support": _trace_support_class(), "rail_shape_sample_counts": _trace_rail_samples,
			"rail_support_frames_by_count": _trace_rail_frames, "observed_flags": _trace_exchange_flags.keys(),
			"rail_probe_frames_by_count": _trace_rail_probe_frames,
			"close_reason": _mission._exchange_sm.blue_close_reason, "retry_reason": _mission._exchange_sm.blue_retry_reason,
			"zero_oracle_audit": _mission.get_zero_oracle_audit(),
		})
		print("FORK_GRID " + JSON.stringify(result))
		_seed_idx += 1
		if _seed_idx >= _seeds_list.size():
			_cleanup_and_quit(0)
		else:
			_need_apply_seed = true
		return false

	if _sim_ticks % 120 == 0:
		var pos := Vector2(pose.x, pose.y)
		if _mission._phase in DRIVE_PHASES:
			if _has_prev_sample:
				if pos.distance_to(_last_sample_pos) < 1.0:
					_cur_still_s += 1.0
					if _cur_still_s > _longest_still_s:
						_longest_still_s = _cur_still_s
				else:
					_cur_still_s = 0.0
			_last_sample_pos = pos
			_has_prev_sample = true
		else:
			_cur_still_s = 0.0
			_has_prev_sample = false

	if _mission._phase in ["DONE", "STOPPED"] or _sim_time_s >= 185.0:
		var sc: Dictionary = _mission.compute_score()
		if _trace_exchange:
			_trace_exchange_result(sc)
		var park_ov_pct := int(roundf(float(sc.get("park_overlap_frac", 0.0)) * 100.0))
		print(
			"RESULT seed=%d t=%.1f phase=%s stop=%s laps=%d exch=%s parked=%s park_ov=%d%% recoveries=%d longest_still_s=%.1f lv=%d pts=%d/390 wc=%s vc=%s preset=%s"
			% [
				_seed,
				_sim_time_s,
				str(_mission._phase),
				str(_mission._stop_reason),
				int(_mission._laps),
				str(_mission._exchange_result),
				str(_mission._parked),
				park_ov_pct,
				int(_mission._stall_recoveries),
				_longest_still_s,
				int(_mission._line_violations),
				int(sc.get("total_pts", 0)),
				str(sc.get("wall_contacts", [])),
				str(sc.get("vehicle_contacts", [])),
				str(_world.obstacle_preset if _world != null else ""),
			]
		)
		_seed_idx += 1
		if _seed_idx >= _seeds_list.size():
			_cleanup_and_quit(0)
			return false
		_need_apply_seed = true
	return false


func _trace_settled_rail_support() -> void:
	# Sample before the robot gets to the pit. Both rails share a single body.
	var tire: RigidBody3D = _arena_builder.get_blue_tire()
	if tire == null:
		return
	var state := PhysicsServer3D.body_get_direct_state(tire.get_rid())
	if state == null:
		return
	var supporting_shapes: Dictionary = {}
	for i in range(state.get_contact_count()):
		var body := state.get_contact_collider_object(i) as Node
		if body == null or body.get_meta("arena_kind", "") != "pit_rail":
			continue
		var normal := state.get_contact_local_normal(i)
		var separation := (state.get_contact_local_position(i) - state.get_contact_collider_position(i)).dot(normal)
		if normal.y > 0.5 and separation <= RobotRig3D.PHYSICAL_CONTACT_SEP_TOL_M:
			var key := "%s:%d" % [body.name, state.get_contact_collider_shape(i)]
			supporting_shapes[key] = true
	for key in supporting_shapes:
		_trace_rail_samples[key] = int(_trace_rail_samples.get(key, 0)) + 1
	_trace_rail_frames[mini(2, supporting_shapes.size())] += 1

	if _sim_ticks % 12 == 0:
		# The tire's reported contact manifold can omit one or both rail shapes.
		# Probe its existing convex segments 1.5 mm down, without moving any body.
		var params := PhysicsShapeQueryParameters3D.new()
		params.collision_mask = ArenaBuilder.LAYER_BARRIER
		var space := tire.get_world_3d().direct_space_state
		var probe_shapes: Dictionary = {}
		for child in tire.get_children():
			var segment := child as CollisionShape3D
			if segment == null or segment.disabled:
				continue
			params.shape = segment.shape
			params.transform = segment.global_transform.translated(Vector3.DOWN * RobotRig3D.PHYSICAL_CONTACT_SEP_TOL_M)
			for contact in space.intersect_shape(params):
				var rail := contact["collider"] as Node
				if rail != null and rail.get_meta("arena_kind", "") == "pit_rail":
					probe_shapes["%s:%d" % [rail.name, int(contact["shape"])]] = true
		_trace_rail_probe_frames[mini(2, probe_shapes.size())] += 1


func _trace_support_class() -> String:
	# Require a majority of the observed probe frames. Nine samples are available.
	var samples := _trace_rail_probe_frames[0] + _trace_rail_probe_frames[1] + _trace_rail_probe_frames[2]
	if samples < 3:
		return "unknown"
	if _trace_rail_probe_frames[2] * 2 > samples:
		return "both_rails"
	if (_trace_rail_probe_frames[1] + _trace_rail_probe_frames[2]) * 2 > samples:
		return "one_rail"
	return "no_rails"


func _trace_exchange_tick(snap: Dictionary, true_pose: Vector3, previous_v_cmd: float) -> void:
	_trace_max_tilt_deg = maxf(_trace_max_tilt_deg, absf(float(snap.get("tilt_deg", 0.0))))
	if _sim_ticks >= 24 and _sim_ticks <= 120:
		_trace_settled_rail_support()
	if _mission._exchange_started_s < 0.0 and (bool(snap.get("wall_contact", false)) or bool(snap.get("pit_wall_contact", false))):
		_trace_pre_exchange_walls += 1
	if _mission._phase != "EXCHANGE":
		return

	_trace_exchange_flags["entered"] = true
	var sm := _mission._exchange_sm
	var sub: String = sm.exchange_subphase
	var entered := sub != _prev_exch_sub
	var sensed_pose: Vector3 = _mission._ekf.get_pose_in()
	var camera: Dictionary = _mission._last_cam_read
	var observed_at := float(camera.get("blue_tire_est_observed_at_s", -1.0))
	var estimate_age := _mission._t - observed_at if observed_at >= 0.0 else -1.0
	var fresh := estimate_age >= 0.0 and estimate_age <= 0.6
	var box := _world.get_pit_box(_mission._resolved_box)
	var gated_fork := sm.uses_live_sensed_fork(_mission._is_zero_oracle_active(), true)
	var has_estimate := camera.has("blue_tire_est_in") or (not gated_fork and camera.has("blue_tire_pos_in"))
	var target: Vector2 = camera.get("blue_tire_est_in", Vector2.ZERO) if gated_fork else sm._resolve_sensed_blue_target({"cam_read": camera}, box)
	var nominal_fallback := not gated_fork and not has_estimate
	var tire_pos: Vector2 = snap.get("blue_tire_pos_in", Vector2.ZERO)
	var local_target := SensorSuite.to_local(sensed_pose, target)
	var local_true := SensorSuite.to_local(true_pose, tire_pos)
	var estimate_error := local_target - SensorSuite.to_local(sensed_pose, tire_pos)
	var heading_error := absf(rad_to_deg(SensorSuite.wrap_angle(PI - sensed_pose.z)))
	var lateral_error := absf(sensed_pose.y - target.y)
	var safe_stage_x := sm.fork_safe_stage_x(sensed_pose.x) if gated_fork else (
		sensed_pose.x >= MissionExchangeSm.BLUE_STAGE_X_IN - 0.5
		and sensed_pose.x <= MissionExchangeSm.PIT_STAGE_BACKOFF_X_IN + 2.0
	)
	var pocket := minf(MissionExchangeSm.FORK_POCKET_OFFSET_IN, maxf(1.97, 0.5 * _robot_cfg.chassis_length_in - 1.732))
	var sensed_v: float = _mission._sensed_v_in_s
	var previous_v_in_s := previous_v_cmd * _mission._v_max_in_s
	var tine_touch := bool(snap.get("fork_tine_touch", false)) if gated_fork else bool(snap.get("blue_tire_in_intake", false))
	var tine_touch_source := "contact" if gated_fork else "legacy_intake_proxy"
	var gate_touch := bool(snap.get("gate_touch", false))
	var tire_height := float(snap.get("blue_tire_height_m", 0.0))
	var event := "sample"
	if entered:
		event = "%s_entry" % sub

	if _robot_cfg.mechanism_id == "fork_and_54mm_gate":
		if entered and sub == "align_blue" and (heading_error > 2.0 or lateral_error > 0.20 or not safe_stage_x or (gated_fork and not fresh)):
			_trace_exchange_flags["stage_skew"] = true
			event = "stage_skew"
		if sub == "align_blue":
			if entered:
				_trace_stall_s = 0.0
			if not entered and previous_v_in_s > 1.0 and absf(sensed_v) < 0.8 and (tine_touch or bool(snap.get("blue_tire_contact", false))):
				_trace_stall_s += FIXED_DT
			else:
				_trace_stall_s = 0.0
			if _trace_stall_s >= 0.5 and _trace_support_class() in ["both_rails", "one_rail"]:
				_trace_exchange_flags["rail_bind"] = true
			if not fresh and (nominal_fallback or previous_v_in_s > 1.0):
				_trace_exchange_flags["stale_estimate"] = true
			if tire_height < 0.005 and local_true.x < pocket + 4.0 and absf(local_true.y) < 1.5:
				_trace_exchange_flags["floor_limit"] = true
		var premature := (not fresh or not sm._fork_pocket_seated(local_target)) if gated_fork else (
			sm.blue_close_reason != "pocket_contact" or local_target.x < pocket - 0.45
		)
		if entered and sub == "close_gate" and premature:
			_trace_exchange_flags["premature_close"] = true
			event = "premature_close"

	if not entered and _sim_ticks % 12 != 0:
		return
	var record := {
		"seed": _seed, "t_s": _sim_time_s, "event": event, "subphase": sub,
		"sensed_pose_in_rad": [sensed_pose.x, sensed_pose.y, sensed_pose.z],
		"true_pose_in_rad": [true_pose.x, true_pose.y, true_pose.z],
		"estimate_in": [target.x, target.y] if has_estimate else null,
		"stage_motion": sm.fork_stage_motion if gated_fork and sub == "stage_blue" else "",
		"estimate_age_s": estimate_age if estimate_age >= 0.0 else null,
		"estimate_fresh": fresh, "nominal_fallback": nominal_fallback,
		"camera_tire_visible": bool(camera.get("blue_tire_visible", false)),
		"local_estimate_error_in": [estimate_error.x, estimate_error.y] if has_estimate else null,
		"heading_error_deg": heading_error, "lateral_error_in": lateral_error,
		"safe_stage_x": safe_stage_x,
		"commanded_v_in_s": float(_last_mission_out.get("v_cmd", 0.0)) * _mission._v_max_in_s,
		"commanded_w_rad_s": float(_last_mission_out.get("w_cmd", 0.0)) * _mission._w_max_rad_s,
		"sensed_v_in_s": sensed_v, "sensed_w_rad_s": _mission._sensed_w_rad_s,
		"stall_s": sm.fork_stall_s if gated_fork else _trace_stall_s,
		"retry": sm.align_retries, "exchange_attempt": sm.exchange_attempt,
		"tine_touch": tine_touch, "tine_touch_source": tine_touch_source, "gate_touch": gate_touch,
		"true_robot_tire_contact": bool(snap.get("blue_tire_contact", false)),
		"close_reason": sm.blue_close_reason, "retry_reason": sm.blue_retry_reason,
		"local_pocket_error_in": [local_target.x - pocket, local_target.y] if has_estimate or nominal_fallback else null,
		"true_local_pocket_error_in": [local_true.x - pocket, local_true.y],
		"true_pocket_miss": entered and sub == "close_gate" and (
			local_true.x < pocket - 0.45 or local_true.x > pocket + 0.30 or absf(local_true.y) > 1.35
		),
		"true_tire_height_m": tire_height, "rail_support": _trace_support_class(),
		"pre_exchange_wall_contact_ticks": _trace_pre_exchange_walls,
	}
	if _fork_grid:
		record["case"] = _seed_idx
	print("EXCH_JSON " + JSON.stringify(record))


func _trace_exchange_result(score: Dictionary) -> void:
	var pickup_points := int(score.get("blue_pickup_pts", 0))
	var physical_pickup := pickup_points > 0 and not _mission._blue_revoked
	var failure := ""
	if not physical_pickup:
		failure = "route_entry" if not _trace_exchange_flags.has("entered") else "unclassified"
		for reason in ["stage_skew", "premature_close", "floor_limit", "rail_bind", "stale_estimate"]:
			if _trace_exchange_flags.has(reason):
				failure = reason
				break
	print("EXCH_JSON " + JSON.stringify({
		"seed": _seed, "event": "result", "t_s": _sim_time_s,
		"exchange_result": _mission._exchange_result, "physical_pickup": physical_pickup,
		"close_reason": _mission._exchange_sm.blue_close_reason,
		"retry_reason": _mission._exchange_sm.blue_retry_reason,
		"blue_pickup_pts": pickup_points, "blue_revoked": _mission._blue_revoked,
		"failure_class": failure, "observed_flags": _trace_exchange_flags.keys(),
		"rail_support": _trace_support_class(), "rail_shape_sample_counts": _trace_rail_samples,
		"rail_support_frames_by_count": _trace_rail_frames,
		"rail_probe_frames_by_count": _trace_rail_probe_frames,
		"pre_exchange_wall_contact_ticks": _trace_pre_exchange_walls,
		"park_overlap_frac": float(score.get("park_overlap_frac", 0.0)),
		"false_park": _mission._phase == "DONE" and float(score.get("park_overlap_frac", 0.0)) < 0.75,
		"tipped": _mission._stop_reason == "tipped", "max_tilt_deg": _trace_max_tilt_deg,
		"zero_oracle_audit": _mission.get_zero_oracle_audit(),
		"spare_tire_spawn": _world.physical_perturbations.get("spare_tire_spawn", {}),
		"physical_perturbations_variant_hex_sha256": var_to_bytes(_world.physical_perturbations).hex_encode().sha256_text(),
	}))


func _cleanup_and_quit(code: int) -> void:
	_sweep_ready = false
	_mission = null
	_robot_rig = null
	_arena_builder = null
	if _sweep_root != null and is_instance_valid(_sweep_root):
		if _sweep_root.get_parent() != null:
			_sweep_root.get_parent().remove_child(_sweep_root)
		_sweep_root.free()
		_sweep_root = null
	if _sweep_viewport != null and is_instance_valid(_sweep_viewport):
		if _sweep_viewport.get_parent() != null:
			_sweep_viewport.get_parent().remove_child(_sweep_viewport)
		_sweep_viewport.free()
		_sweep_viewport = null
	ArenaBuilder.clear_procedural_textures()
	quit(code)
