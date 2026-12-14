class_name RobotRig3D
extends RigidBody3D

const IN_TO_M := 0.0254
const M_TO_IN := 1.0 / 0.0254
const LIFT_SPEED_M_S := 0.12
const GATE_SPEED_OPEN_S := 3.0
const FORK_CARRY_LIFT_M := 0.045
const FORK_POCKET_X_M := 0.082
const FORK_TINE_THICKNESS_M := 0.004
const CARRIAGE_BASE_Y_M := 0.002
const FRONT_SKIRT_CLEARANCE_M := 0.018
const SIZING_BOX_M := 0.254
const PHYSICAL_CONTACT_SEP_TOL_M := 0.0015  # 1.5 mm physical-touch cutoff (filters Jolt's 20 mm speculative contact halo)
const DEFAULT_LIFT_MAX_FORCE_N := 19.0
const DEFAULT_TIRE_MASS_KG := 0.078
const WEDGE_TOE_SKIM_M := 0.0015
const WEDGE_BEVEL_DEG := 10.0
const WEDGE_THICK_M := 0.0012
const MANDREL_PIN_DIAMETER_M := 0.034
const MANDREL_PIN_HEIGHT_M := 0.032
const MANDREL_COLLAR_DIAMETER_M := 0.056

@export var auto_build_on_ready: bool = false
@export var physics_only: bool = false

var _cfg: RobotConfig = null
var _arena_y: float = ArenaBuilder.ARENA_SURFACE_Y
var _asset_library: AssetLibrary = AssetLibrary.new()
var _arena_ref: ArenaBuilder = null

var _exploded_factor: float = 0.0
var _sizing_box_visible: bool = false
var _ekf_pose_in: Vector3 = Vector3.ZERO
var _ekf_visible: bool = false

var _current_lift_m: float = FORK_CARRY_LIFT_M
var _current_gate_open: float = 0.0
var _victory_flag_up: bool = false
var _victory_flag_blend: float = 0.0
var _cmd_v: float = 0.0
var _cmd_w: float = 0.0
var _cmd_lift_target_m: float = FORK_CARRY_LIFT_M
var _cmd_gate_target_open: float = 0.0
var _cmd_updated_this_tick: bool = false

var _wheel_angles_rad: Vector2 = Vector2.ZERO
var _encoder_angles_rad: Vector2 = Vector2.ZERO
var _encoder_tick_accum: Vector2 = Vector2.ZERO
var _encoder_ticks: Vector2i = Vector2i.ZERO
var _last_encoder_delta: Vector2 = Vector2.ZERO
var _roller_angle_rad: float = 0.0
var _last_drive_forces: Dictionary = {}
var _hw_noise: Dictionary = {}
var _mechanism_snap_hold_frames: int = 0
var _prev_v_m_s: float = 0.0
var _prev_duty_lr: Vector2 = Vector2.ZERO
var _energy_mwh: float = 0.0
var _thermal_delta_t_c: float = 0.0
var _lift_stalled: bool = false
var _gate_stalled: bool = false
var _lift_external_load_n: float = 0.0
var _gate_external_load_n: float = 0.0
var _last_lift_load_n: float = 0.0
var _base_mass_kg: float = 1.0
var _base_com_local_m: Vector3 = Vector3(0.0, 0.04, 0.0)
var _effective_com_local_m: Vector3 = Vector3(0.0, 0.04, 0.0)
var _carried_tire_mass_kg: float = 0.0
var _carried_tire_override: int = -1
var _carried_tire_override_mass_kg: float = DEFAULT_TIRE_MASS_KG
var _tire_cache_frame: int = -1
var _tire_cache_robot_pos: Vector3 = Vector3(INF, INF, INF)
var _tire_cache_robot_fwd: Vector3 = Vector3(INF, INF, INF)
var _tire_cache_red_wpos: Vector3 = Vector3(INF, INF, INF)
var _tire_cache_blue_wpos: Vector3 = Vector3(INF, INF, INF)
var _tire_cache_lift_m: float = -1.0
var _tire_cache_gate_open: float = -1.0
var _tire_cache_red_contact: bool = false
var _tire_cache_red_height_m: float = 0.0
var _tire_cache_red_pos_in: Vector2 = Vector2.ZERO
var _tire_cache_red_carried: bool = false
var _tire_cache_blue_contact: bool = false
var _tire_cache_blue_height_m: float = 0.0
var _tire_cache_blue_pos_in: Vector2 = Vector2.ZERO
var _tire_cache_blue_carried: bool = false
var _tire_cache_blue_in_intake: bool = false
var _tire_cache_gate_touch: bool = false
var _tire_cache_blue_source_box: int = 0
var _tire_cache_carried_mass_kg: float = 0.0
var _tire_cache_pocket_detected: bool = false
var _tire_cache_pocket_range_mm: float = -1.0
var _tire_cache_pocket_seated: bool = false

var _carriage: AnimatableBody3D = null
var _gate: AnimatableBody3D = null
var _front_nose_gate_col: CollisionShape3D = null
var _mandrel_shoes: Array[CollisionShape3D] = []
var _mandrel_shoe_visuals: Array[MeshInstance3D] = []
var _mandrel_stripper_vis: MeshInstance3D = null
var _prev_lift_m: float = FORK_CARRY_LIFT_M
var _onboard_cam_anchor: Node3D = null
var _sizing_box: Node3D = null
var _ekf_ghost: Node3D = null
var _victory_flag_pivot: Node3D = null

var _chassis_colliders: Array[CollisionShape3D] = []
var _mech_colliders: Array[CollisionShape3D] = []
var _part_nodes: Dictionary = {}
var _part_base_pos: Dictionary = {}
var _part_explode_offset: Dictionary = {}


func _ready() -> void:
	if auto_build_on_ready and _cfg == null:
		var catalog := ArenaCatalog.load_default()
		if catalog != null:
			var cfg := RobotConfig.default_config(catalog)
			rebuild_from_config(cfg, Vector3(19.479, 39.0, 0.0), ArenaBuilder.ARENA_SURFACE_Y)
			var arena := _resolve_arena_ref()
			if arena != null:
				arena.seat_red_tire_on_robot(self)


func _enter_tree() -> void:
	_sync_mechanism_transforms(true)
	_sync_ekf_ghost_transform()


func set_asset_library(lib: AssetLibrary) -> void:
	_asset_library = lib if lib != null else AssetLibrary.new()


func set_physics_only(enabled: bool) -> void:
	physics_only = enabled


func set_visual_tier(tier: String) -> void:
	if _asset_library == null:
		_asset_library = AssetLibrary.new()
	_asset_library.set_visual_tier(tier)
	if _cfg != null:
		var pose := get_pose_in()
		rebuild_from_config(_cfg, pose, _arena_y)


func set_arena_refs(arena: ArenaBuilder) -> void:
	_arena_ref = arena


func set_hardware_noise(realization: Dictionary) -> void:
	_hw_noise = realization.duplicate(true) if realization != null else {}


func set_lift_external_load_n(load_n: float) -> void:
	_lift_external_load_n = maxf(0.0, load_n) if is_finite(load_n) else 0.0


func set_gate_external_load_n(load_n: float) -> void:
	_gate_external_load_n = maxf(0.0, load_n) if is_finite(load_n) else 0.0


func set_carried_tire_state(carried: bool, tire_mass_kg: float = DEFAULT_TIRE_MASS_KG) -> void:
	_carried_tire_override = 1 if carried else 0
	_carried_tire_override_mass_kg = clampf(tire_mass_kg, 0.01, 1.0) if is_finite(tire_mass_kg) else DEFAULT_TIRE_MASS_KG
	_tire_cache_frame = -1
	_refresh_carried_tire_com()


func clear_carried_tire_override() -> void:
	_carried_tire_override = -1
	_tire_cache_frame = -1
	_refresh_carried_tire_com()


func get_encoder_ticks() -> Vector2i:
	return _encoder_ticks


func get_last_encoder_delta() -> Vector2:
	return _last_encoder_delta


func get_encoder_angles_rad() -> Vector2:
	return _encoder_angles_rad


func get_wheel_slip_metrics() -> Dictionary:
	var max_lift_n := _resolve_lift_max_force_n()
	return {
		"slip_ratio": float(_last_drive_forces.get("slip_ratio", 0.0)),
		"slip_ratio_l": float(_last_drive_forces.get("slip_ratio_l", 0.0)),
		"slip_ratio_r": float(_last_drive_forces.get("slip_ratio_r", 0.0)),
		"normal_l_n": float(_last_drive_forces.get("normal_l_n", 0.0)),
		"normal_r_n": float(_last_drive_forces.get("normal_r_n", 0.0)),
		"long_cap_l_n": float(_last_drive_forces.get("long_cap_l_n", 0.0)),
		"long_cap_r_n": float(_last_drive_forces.get("long_cap_r_n", 0.0)),
		"lat_force_l_n": float(_last_drive_forces.get("lat_force_l_n", 0.0)),
		"lat_force_r_n": float(_last_drive_forces.get("lat_force_r_n", 0.0)),
		"omega_ground_l": float(_last_drive_forces.get("omega_ground_l", 0.0)),
		"omega_ground_r": float(_last_drive_forces.get("omega_ground_r", 0.0)),
		"omega_enc_l": float(_last_drive_forces.get("omega_enc_l", 0.0)),
		"omega_enc_r": float(_last_drive_forces.get("omega_enc_r", 0.0)),
		"encoder_ticks": _encoder_ticks,
		"encoder_delta": _last_encoder_delta,
		"encoder_angles_rad": _encoder_angles_rad,
		"power_w": float(_last_drive_forces.get("power_w", 0.0)),
		"energy_mwh": _energy_mwh,
		"thermal_delta_t_c": _thermal_delta_t_c,
		"lift_stalled": _lift_stalled,
		"gate_stalled": _gate_stalled,
		"lift_load_n": _last_lift_load_n,
		"lift_max_force_n": max_lift_n,
		"carried_tire_mass_kg": _carried_tire_mass_kg,
		"com_local_m": _effective_com_local_m,
		"base_com_local_m": _base_com_local_m,
	}


func get_config() -> RobotConfig:
	return _cfg


func has_pickup() -> bool:
	return _cfg != null and _cfg.has_pickup


func get_chassis_collision_shapes() -> Array[CollisionShape3D]:
	return _chassis_colliders.duplicate()


func get_mechanism_colliders() -> Array[CollisionShape3D]:
	return _mech_colliders.duplicate()


func get_part_nodes() -> Dictionary:
	return _part_nodes.duplicate()


func get_onboard_camera_anchor() -> Node3D:
	return _onboard_cam_anchor


func get_exploded_factor() -> float:
	return _exploded_factor


func is_sizing_box_visible() -> bool:
	return _sizing_box_visible


func set_victory_flag_up(up: bool) -> void:
	_victory_flag_up = up
	_sync_victory_flag_transform()


func is_victory_flag_up() -> bool:
	return _victory_flag_up


func get_pose_in() -> Vector3:
	var p := global_position if is_inside_tree() else position
	var b := global_basis if is_inside_tree() else transform.basis
	var arena_pos := ArenaBuilder.world_to_arena_in(p, _arena_y)
	var heading := atan2(-b.x.z, b.x.x)
	return Vector3(arena_pos.x, arena_pos.y, heading)


func _pocket_x_m() -> float:
	if _cfg == null:
		return FORK_POCKET_X_M
	return minf(FORK_POCKET_X_M, maxf(0.050, 0.5 * _cfg.chassis_length_in * IN_TO_M - 0.044))


func _wedge_crest_top_y_m() -> float:
	var bevel_rad := deg_to_rad(WEDGE_BEVEL_DEG)
	var wedge_len := 0.044
	var wedge_thick := WEDGE_THICK_M
	var toe_offset_y := (0.5 * wedge_len) * sin(-bevel_rad) - (0.5 * wedge_thick) * cos(bevel_rad)
	var wedge_local_y := (WEDGE_TOE_SKIM_M - CARRIAGE_BASE_Y_M) - toe_offset_y
	return wedge_local_y + (0.5 * wedge_len) * sin(bevel_rad) + (0.5 * wedge_thick) * cos(bevel_rad)


func get_tire_pocket_transform() -> Transform3D:
	var mech_id := _resolve_pickup_mechanism()
	var local_y := (
		_current_lift_m
		+ CARRIAGE_BASE_Y_M
		+ FORK_TINE_THICKNESS_M
		+ 0.5 * ArenaBuilder.TIRE_THICKNESS_M
		+ 0.0003
	)
	if mech_id == "beveled_wedge_roller_scoop":
		local_y = (
			_current_lift_m
			+ CARRIAGE_BASE_Y_M
			+ _wedge_crest_top_y_m()
			+ 0.5 * ArenaBuilder.TIRE_THICKNESS_M
			+ 0.0005
		)
	elif mech_id == "bore_mandrel_fork":
		# Tire sits centered on the hanging Ø34 mm mandrel pin below the overhead collar (y=0.032..0.036 m)
		local_y = _current_lift_m + CARRIAGE_BASE_Y_M + 0.0168
	var local_xf := Transform3D(Basis.IDENTITY, Vector3(_pocket_x_m(), local_y, 0.0))
	if is_inside_tree():
		return global_transform * local_xf
	return transform * local_xf


func rebuild_from_config(cfg: RobotConfig, spawn_pose_in: Vector3, arena_y: float) -> void:
	if cfg == null:
		var catalog := ArenaCatalog.load_default()
		cfg = RobotConfig.default_config(catalog) if catalog != null else RobotConfig.new()
	_cfg = cfg.clone()
	_arena_y = arena_y if is_finite(arena_y) else ArenaBuilder.ARENA_SURFACE_Y

	_clear_robot_children()

	var gates := _cfg.evaluate_gates()
	_base_mass_kg = maxf(0.1, _cfg.get_total_mass_kg())
	mass = _base_mass_kg
	var raw_com: Variant = gates.get("com_local_m", Vector3(0.0, 0.04, 0.0))
	_base_com_local_m = raw_com as Vector3 if (raw_com is Vector3) else Vector3(0.0, 0.04, 0.0)
	_carried_tire_mass_kg = 0.0
	_carried_tire_override = -1
	_effective_com_local_m = _base_com_local_m
	center_of_mass_mode = RigidBody3D.CENTER_OF_MASS_MODE_CUSTOM
	center_of_mass = _base_com_local_m
	inertia = Vector3.ZERO
	contact_monitor = true
	max_contacts_reported = 64
	can_sleep = false
	continuous_cd = true
	linear_damp = 0.05
	angular_damp = 0.15
	collision_layer = ArenaBuilder.LAYER_ROBOT
	collision_mask = (
		ArenaBuilder.LAYER_WORLD
		| ArenaBuilder.LAYER_BARRIER
		| ArenaBuilder.LAYER_PLUSH
		| ArenaBuilder.LAYER_HUMAN
		| ArenaBuilder.LAYER_TIRE
	)

	var glide_mat := PhysicsMaterial.new()
	glide_mat.friction = 0.0
	glide_mat.bounce = 0.0
	physics_material_override = glide_mat

	linear_velocity = Vector3.ZERO
	angular_velocity = Vector3.ZERO
	var spawn_world := ArenaBuilder.arena_in_to_world(spawn_pose_in.x, spawn_pose_in.y, 0.0, _arena_y)
	var spawn_basis := Basis(Vector3.UP, spawn_pose_in.z)
	transform = Transform3D(spawn_basis, spawn_world)
	if is_inside_tree():
		PhysicsServer3D.body_set_state(get_rid(), PhysicsServer3D.BODY_STATE_TRANSFORM, global_transform)
		PhysicsServer3D.body_set_state(get_rid(), PhysicsServer3D.BODY_STATE_LINEAR_VELOCITY, Vector3.ZERO)
		PhysicsServer3D.body_set_state(get_rid(), PhysicsServer3D.BODY_STATE_ANGULAR_VELOCITY, Vector3.ZERO)

	_current_lift_m = FORK_CARRY_LIFT_M if _cfg.has_pickup else 0.0
	_prev_lift_m = _current_lift_m
	_current_gate_open = 0.0
	_victory_flag_up = false
	_victory_flag_blend = 0.0
	_cmd_v = 0.0
	_cmd_w = 0.0
	_cmd_lift_target_m = _current_lift_m
	_cmd_gate_target_open = 0.0
	_cmd_updated_this_tick = false
	_wheel_angles_rad = Vector2.ZERO
	_encoder_angles_rad = Vector2.ZERO
	_encoder_tick_accum = Vector2.ZERO
	_encoder_ticks = Vector2i.ZERO
	_last_encoder_delta = Vector2.ZERO
	_roller_angle_rad = 0.0
	_last_drive_forces = {}
	_mechanism_snap_hold_frames = 0
	_prev_v_m_s = 0.0
	_prev_duty_lr = Vector2.ZERO
	_energy_mwh = 0.0
	_thermal_delta_t_c = 0.0
	_lift_stalled = false
	_gate_stalled = false
	_lift_external_load_n = 0.0
	_gate_external_load_n = 0.0
	_last_lift_load_n = 0.0
	_tire_cache_frame = -1

	_build_chassis_colliders()
	if not physics_only:
		_build_visual_parts()
	_build_mechanism()
	_build_helpers()

	_sync_mechanism_transforms(true)
	if not physics_only:
		_apply_exploded_transforms()


func apply_drive_command(
	v_cmd: float,
	w_cmd: float,
	lift_target_m: float,
	gate_open: float,
	dt: float
) -> void:
	_cmd_v = clampf(v_cmd, -1.0, 1.0) if is_finite(v_cmd) else 0.0
	_cmd_w = clampf(w_cmd, -1.0, 1.0) if is_finite(w_cmd) else 0.0

	if _cfg != null and _cfg.has_pickup:
		_cmd_lift_target_m = clampf(lift_target_m, 0.0, 0.12) if is_finite(lift_target_m) else FORK_CARRY_LIFT_M
		_cmd_gate_target_open = clampf(gate_open, 0.0, 1.0) if is_finite(gate_open) else 0.0
	else:
		_cmd_lift_target_m = 0.0
		_cmd_gate_target_open = 0.0

	var step_dt := maxf(0.0, dt) if is_finite(dt) else 0.0
	if step_dt > 0.0:
		_advance_mechanism_actuators(step_dt)
		_cmd_updated_this_tick = true


func _physics_process(delta: float) -> void:
	if _cfg == null:
		return

	if not _cmd_updated_this_tick:
		_advance_mechanism_actuators(delta)
	_cmd_updated_this_tick = false

	_apply_wheel_dynamics_and_grip(delta)
	_apply_bare_floor_mechanism_forces(delta)
	_guard_tire_wall_pinch()
	_sync_mechanism_transforms(false)
	_prev_lift_m = _current_lift_m


func _resolve_pickup_mechanism() -> String:
	if _cfg == null:
		return "none_race_only"
	if _cfg.mechanism_id in ["beveled_wedge_roller_scoop", "bore_mandrel_fork"]:
		return _cfg.mechanism_id
	var pm: Variant = _cfg.get("pickup_mechanism")
	if pm is String and not str(pm).is_empty():
		return str(pm)
	return _cfg.mechanism_id


func _resolve_lift_max_force_n() -> float:
	if _cfg != null and _cfg.lift_max_force_n > 0.0:
		return _cfg.lift_max_force_n
	return DEFAULT_LIFT_MAX_FORCE_N


func _detect_carriage_jam_force_n(max_lift_n: float) -> float:
	if not is_inside_tree() or _carriage == null or not is_instance_valid(_carriage) or not _carriage.is_inside_tree():
		return 0.0
	var moving_up := _cmd_lift_target_m > _current_lift_m + 1e-4
	var moving_down := _cmd_lift_target_m < _current_lift_m - 1e-4
	if not moving_up and not moving_down:
		return 0.0
	var mech_id := _resolve_pickup_mechanism()
	if moving_down and (mech_id == "bore_mandrel_fork" or mech_id == "beveled_wedge_roller_scoop"):
		return 0.0
	var cds := PhysicsServer3D.body_get_direct_state(_carriage.get_rid())
	if cds == null:
		return 0.0
	var inv_xf := global_transform.affine_inverse()
	for k in range(cds.get_contact_count()):
		var col_obj := cds.get_contact_collider_object(k)
		if col_obj == null or not is_instance_valid(col_obj):
			continue
		if col_obj is RigidBody3D:
			var rb := col_obj as RigidBody3D
			var tds := PhysicsServer3D.body_get_direct_state(rb.get_rid())
			if tds == null:
				continue
			for tk in range(tds.get_contact_count()):
				var tcol := tds.get_contact_collider_object(tk)
				if tcol is StaticBody3D:
					var nrm := tds.get_contact_local_normal(tk)
					if moving_up and nrm.y < -0.5:
						return max_lift_n + 5.0
					if moving_down and nrm.y > 0.5:
						var lp := inv_xf * rb.global_position
						if lp.y < _current_lift_m + CARRIAGE_BASE_Y_M - 0.002:
							return max_lift_n + 5.0
	return 0.0


func _detect_gate_pinch_force_n(max_lift_n: float) -> float:
	if not is_inside_tree() or _gate == null or not is_instance_valid(_gate) or not _gate.is_inside_tree():
		return 0.0
	if _cmd_gate_target_open >= _current_gate_open - 1e-3:
		return 0.0
	var mech_id := _resolve_pickup_mechanism()
	if mech_id == "bore_mandrel_fork" or mech_id == "beveled_wedge_roller_scoop":
		return 0.0
	var gds := PhysicsServer3D.body_get_direct_state(_gate.get_rid())
	if gds == null or gds.get_contact_count() == 0:
		return 0.0
	var inv_xf := global_transform.affine_inverse()
	var pocket_x := _pocket_x_m()
	var gate_x := pocket_x + 0.042
	for k in range(gds.get_contact_count()):
		var col_obj := gds.get_contact_collider_object(k)
		if col_obj == null or not is_instance_valid(col_obj) or not (col_obj is RigidBody3D):
			continue
		var rb := col_obj as RigidBody3D
		var lp := inv_xf * rb.global_position
		if lp.x <= pocket_x + 0.016 or lp.x >= gate_x + 0.038:
			continue
		var tds := PhysicsServer3D.body_get_direct_state(rb.get_rid())
		if tds == null:
			continue
		for tk in range(tds.get_contact_count()):
			var tcol := tds.get_contact_collider_object(tk)
			if tcol is StaticBody3D:
				var nrm := tds.get_contact_local_normal(tk)
				if nrm.y > 0.5:
					return max_lift_n + 5.0
	return 0.0


func _guard_tire_wall_pinch() -> void:
	if not is_inside_tree() or _cfg == null or not _cfg.has_pickup:
		return
	var arena := _resolve_arena_ref()
	if arena == null:
		return
	var r_pos := global_position
	var pinched_internal := false
	for tire_v in [arena.get_red_tire(), arena.get_blue_tire()]:
		if not (tire_v is RigidBody3D):
			continue
		var tire: RigidBody3D = tire_v as RigidBody3D
		if not is_instance_valid(tire) or not tire.is_inside_tree():
			continue
		if tire.global_position.distance_squared_to(r_pos) > 0.09:
			continue
		var tds := PhysicsServer3D.body_get_direct_state(tire.get_rid())
		if tds == null or tds.get_contact_count() == 0:
			continue
		var touching_mech := false
		var touching_chassis := false
		var touching_wall_static := false
		for tk in range(tds.get_contact_count()):
			var cb := tds.get_contact_collider_object(tk)
			if cb == null or not is_instance_valid(cb):
				continue
			if cb == _carriage or cb == _gate:
				touching_mech = true
			elif cb == self:
				touching_chassis = true
			elif cb is StaticBody3D:
				var cnode := cb as Node
				var akind := str(cnode.get_meta("arena_kind", ""))
				var nrm := tds.get_contact_local_normal(tk)
				if akind != "pit_rail" and (akind == "wall" or akind == "divider" or absf(nrm.y) < 0.45):
					touching_wall_static = true
		var rel_spd := (tire.linear_velocity - linear_velocity).length()
		var chassis_jolt := (
			linear_velocity.y > 0.22
			or absf(angular_velocity.x) > 1.0
			or absf(angular_velocity.z) > 1.0
			or global_basis.y.dot(Vector3.UP) < 0.996 # > ~5.1 deg tilt
		)
		var internal_pinch := touching_mech and touching_chassis and (rel_spd > 1.2 or chassis_jolt)
		if touching_mech and (touching_wall_static or internal_pinch):
			_mechanism_snap_hold_frames = maxi(_mechanism_snap_hold_frames, 1)
			var lv := tire.linear_velocity
			var spd := lv.length()
			if spd > 0.85:
				lv = lv * (0.85 / spd)
			if lv.y > 0.30:
				lv.y = 0.30
			tire.linear_velocity = lv
			var av := tire.angular_velocity
			var wspd := av.length()
			if wspd > 8.0:
				tire.angular_velocity = av * (8.0 / wspd)
			if internal_pinch:
				pinched_internal = true
		elif touching_mech:
			var lv2 := tire.linear_velocity
			var spd2 := lv2.length()
			if spd2 > 2.0:
				lv2 = lv2 * (2.0 / spd2)
			if lv2.y > 0.70:
				lv2.y = 0.70
			if spd2 > 2.0 or tire.linear_velocity.y > 0.70:
				tire.linear_velocity = lv2
	if pinched_internal:
		# Restore Newton's 3rd law: internal AnimatableBody3D <-> chassis tire pinch cannot
		# inject net upward launch or pitch/roll tipping impulse into the robot rigid body.
		if linear_velocity.y > 0.12:
			linear_velocity.y = 0.12
		if absf(angular_velocity.x) > 0.8 or absf(angular_velocity.z) > 0.8:
			angular_velocity = Vector3(angular_velocity.x * 0.25, angular_velocity.y, angular_velocity.z * 0.25)


func _is_tire_engaged_by_mandrel(tire: RigidBody3D) -> bool:
	if _resolve_pickup_mechanism() != "bore_mandrel_fork" or _current_gate_open > 0.35:
		return false
	if tire == null or not is_instance_valid(tire) or not tire.is_inside_tree() or not is_inside_tree():
		return false
	var local_p := global_transform.affine_inverse() * tire.global_position
	var radial_err := Vector2(local_p.x - _pocket_x_m(), local_p.z).length()
	var tire_cy_car := local_p.y - (_current_lift_m + CARRIAGE_BASE_Y_M)
	return radial_err <= 0.015 and tire_cy_car >= -0.002 and tire_cy_car <= 0.032


func _inspect_tire_robot_contacts(tire: RigidBody3D) -> Vector2i:
	# Returns Vector2i(touching_robot, touching_gate) using physical separation cutoff for gate_touch.
	if tire == null or not is_instance_valid(tire) or not tire.is_inside_tree():
		return Vector2i.ZERO
	var touching_robot := 1 if _is_tire_engaged_by_mandrel(tire) else 0
	var touching_gate := 0
	var ds := PhysicsServer3D.body_get_direct_state(tire.get_rid())
	if ds != null:
		var cc := ds.get_contact_count()
		for k in range(cc):
			var cb := ds.get_contact_collider_object(k)
			if cb == self or cb == _carriage or cb == _gate:
				touching_robot = 1
			if cb == _gate and _gate != null and is_instance_valid(_gate):
				var lp := ds.get_contact_local_position(k)
				var cp := ds.get_contact_collider_position(k)
				var nrm := ds.get_contact_local_normal(k)
				if (lp - cp).dot(nrm) <= PHYSICAL_CONTACT_SEP_TOL_M:
					touching_gate = 1
		return Vector2i(touching_robot, touching_gate)
	for cb in tire.get_colliding_bodies():
		if cb == self or cb == _carriage or cb == _gate:
			touching_robot = 1
		if cb == _gate and _gate != null and is_instance_valid(_gate):
			touching_gate = 1
	return Vector2i(touching_robot, touching_gate)


func _is_tire_touching_robot(tire: RigidBody3D) -> bool:
	return _inspect_tire_robot_contacts(tire).x != 0


func _ensure_tire_contact_cache(
	pose_in: Vector3,
	chassis_red_contact: bool = false,
	chassis_blue_contact: bool = false
) -> void:
	var arena := _resolve_arena_ref()
	var red_tire: RigidBody3D = arena.get_red_tire() if arena != null else null
	var blue_tire: RigidBody3D = arena.get_blue_tire() if arena != null else null
	var cur_frame := Engine.get_physics_frames() if is_inside_tree() else -2
	var r_wpos := global_position if is_inside_tree() else position
	var r_wfwd := global_basis.x if is_inside_tree() else basis.x
	var red_wpos := (red_tire.global_position if red_tire.is_inside_tree() else red_tire.position) if (red_tire != null and is_instance_valid(red_tire)) else Vector3(INF, INF, INF)
	var blue_wpos := (blue_tire.global_position if blue_tire.is_inside_tree() else blue_tire.position) if (blue_tire != null and is_instance_valid(blue_tire)) else Vector3(INF, INF, INF)

	var cache_valid := (
		cur_frame >= 0
		and _tire_cache_frame == cur_frame
		and _tire_cache_robot_pos == r_wpos
		and _tire_cache_robot_fwd == r_wfwd
		and _tire_cache_red_wpos == red_wpos
		and _tire_cache_blue_wpos == blue_wpos
		and _tire_cache_lift_m == _current_lift_m
		and _tire_cache_gate_open == _current_gate_open
	)
	if cache_valid:
		if chassis_red_contact and not _tire_cache_red_contact:
			_tire_cache_red_contact = true
			if red_tire != null and is_instance_valid(red_tire):
				var rd := Vector2(red_wpos.x - r_wpos.x, red_wpos.z - r_wpos.z).length() if is_inside_tree() else 0.0
				_tire_cache_red_carried = _tire_cache_red_height_m >= 0.025 and rd < 0.25
		if chassis_blue_contact and not _tire_cache_blue_contact:
			_tire_cache_blue_contact = true
			if blue_tire != null and is_instance_valid(blue_tire):
				var bd := Vector2(blue_wpos.x - r_wpos.x, blue_wpos.z - r_wpos.z).length() if is_inside_tree() else 99.0
				_tire_cache_blue_carried = _tire_cache_blue_height_m >= 0.025 and bd < 0.25
		return

	_tire_cache_frame = cur_frame
	_tire_cache_robot_pos = r_wpos
	_tire_cache_robot_fwd = r_wfwd
	_tire_cache_red_wpos = red_wpos
	_tire_cache_blue_wpos = blue_wpos
	_tire_cache_lift_m = _current_lift_m
	_tire_cache_gate_open = _current_gate_open

	var carried_mass := 0.0
	var red_contact := chassis_red_contact
	var red_pos_in := Vector2(pose_in.x, pose_in.y)
	var red_height_m := 0.0
	var red_carried := false
	if red_tire != null and is_instance_valid(red_tire):
		var r_arena := ArenaBuilder.world_to_arena_in(red_wpos, _arena_y)
		red_pos_in = Vector2(r_arena.x, r_arena.y)
		red_height_m = maxf(0.0, red_wpos.y - _arena_y - 0.5 * ArenaBuilder.TIRE_THICKNESS_M)
		var rdx := red_wpos.x - r_wpos.x
		var rdz := red_wpos.z - r_wpos.z
		var r_dist_sq := (rdx * rdx + rdz * rdz) if is_inside_tree() else 0.0
		if not red_contact and red_tire.is_inside_tree() and r_dist_sq <= 0.09:
			red_contact = _is_tire_touching_robot(red_tire)
		var r_near := r_dist_sq < 0.0625 # 0.25^2
		red_carried = red_contact and red_height_m >= 0.025 and r_near
		if red_contact and red_height_m >= 0.018 and r_near:
			carried_mass += maxf(0.01, red_tire.mass)

	var blue_contact := chassis_blue_contact
	var blue_pos_in := Vector2.ZERO
	var blue_height_m := 0.0
	var blue_carried := false
	var blue_in_intake := false
	var gate_touch := false
	var blue_source_box := 0
	if blue_tire != null and is_instance_valid(blue_tire):
		blue_source_box = int(blue_tire.get_meta("source_box", 0))
		var b_arena := ArenaBuilder.world_to_arena_in(blue_wpos, _arena_y)
		blue_pos_in = Vector2(b_arena.x, b_arena.y)
		blue_height_m = maxf(0.0, blue_wpos.y - _arena_y - 0.5 * ArenaBuilder.TIRE_THICKNESS_M)
		var bdx := blue_wpos.x - r_wpos.x
		var bdz := blue_wpos.z - r_wpos.z
		var b_dist_sq := (bdx * bdx + bdz * bdz) if is_inside_tree() else 9999.0
		if blue_tire.is_inside_tree() and b_dist_sq <= 0.09:
			var b_contacts := _inspect_tire_robot_contacts(blue_tire)
			if not blue_contact:
				blue_contact = b_contacts.x != 0
			gate_touch = b_contacts.y != 0
		var b_near := b_dist_sq < 0.0625 # 0.25^2
		blue_carried = blue_contact and blue_height_m >= 0.025 and b_near
		if blue_contact and blue_height_m >= 0.018 and b_near:
			carried_mass += maxf(0.01, blue_tire.mass)
		if is_inside_tree() and blue_tire.is_inside_tree() and has_pickup() and b_dist_sq <= 0.09:
			var local_bp := global_transform.affine_inverse() * blue_wpos
			var px := _pocket_x_m()
			var mech_id_b := _resolve_pickup_mechanism()
			var lifted_y_ok := (
				blue_carried
				or (
					blue_contact
					and blue_height_m >= _current_lift_m - 0.004
					and blue_height_m <= _current_lift_m + 0.024
				)
			)
			var low_y_ok := blue_height_m <= _current_lift_m + 0.026 and local_bp.y <= _current_lift_m + 0.045
			var vertical_ok := lifted_y_ok if _current_lift_m > 0.015 else low_y_ok
			if mech_id_b == "bore_mandrel_fork":
				var mandrel_y_ok := (absf(local_bp.y - _current_lift_m) <= 0.065) if (_current_gate_open > 0.35 or _current_lift_m <= 0.015) else lifted_y_ok
				blue_in_intake = blue_carried or (
					Vector2(local_bp.x - px, local_bp.z).length() <= 0.0195
					and mandrel_y_ok
				)
			elif mech_id_b == "beveled_wedge_roller_scoop":
				blue_in_intake = blue_carried or (
					local_bp.x >= px - 0.027
					and local_bp.x <= px + 0.025
					and absf(local_bp.z) <= 0.045
					and vertical_ok
				)
			else:
				blue_in_intake = (
					local_bp.x >= px - 0.027
					and local_bp.x <= px + 0.013
					and absf(local_bp.z) <= 0.045
					and vertical_ok
				)

	var pocket_detected := false
	var pocket_range_mm := -1.0
	var pocket_seated := false
	if is_inside_tree() and _cfg != null and _cfg.has_pickup and _cfg.has_pocket_sensor:
		var inv_xf_ps := global_transform.affine_inverse()
		var tire_locals: Array[Vector3] = []
		if red_tire != null and is_instance_valid(red_tire) and red_tire.is_inside_tree():
			var rdx_ps := red_wpos.x - r_wpos.x
			var rdz_ps := red_wpos.z - r_wpos.z
			if rdx_ps * rdx_ps + rdz_ps * rdz_ps <= 0.09:
				tire_locals.append(inv_xf_ps * red_wpos)
		if blue_tire != null and is_instance_valid(blue_tire) and blue_tire.is_inside_tree():
			var bdx_ps := blue_wpos.x - r_wpos.x
			var bdz_ps := blue_wpos.z - r_wpos.z
			if bdx_ps * bdx_ps + bdz_ps * bdz_ps <= 0.09:
				tire_locals.append(inv_xf_ps * blue_wpos)
		var ps_raw := SensorSuite.sample_pocket_sensor(tire_locals, _current_lift_m, _pocket_x_m())
		pocket_detected = bool(ps_raw.get("detected", false))
		pocket_range_mm = float(ps_raw.get("range_mm", -1.0))
		pocket_seated = bool(ps_raw.get("seated", false))

	_tire_cache_red_contact = red_contact
	_tire_cache_red_height_m = red_height_m
	_tire_cache_red_pos_in = red_pos_in
	_tire_cache_red_carried = red_carried
	_tire_cache_blue_contact = blue_contact
	_tire_cache_blue_height_m = blue_height_m
	_tire_cache_blue_pos_in = blue_pos_in
	_tire_cache_blue_carried = blue_carried
	_tire_cache_blue_in_intake = blue_in_intake
	_tire_cache_gate_touch = gate_touch
	_tire_cache_blue_source_box = blue_source_box
	_tire_cache_carried_mass_kg = carried_mass
	_tire_cache_pocket_detected = pocket_detected
	_tire_cache_pocket_range_mm = pocket_range_mm
	_tire_cache_pocket_seated = pocket_seated


func _refresh_carried_tire_com() -> void:
	var carried_mass := 0.0
	if _carried_tire_override == 1:
		carried_mass = _carried_tire_override_mass_kg
	elif _carried_tire_override == 0:
		carried_mass = 0.0
	elif is_inside_tree():
		_ensure_tire_contact_cache(get_pose_in())
		carried_mass = _tire_cache_carried_mass_kg
	_carried_tire_mass_kg = carried_mass
	if _carried_tire_mass_kg > 0.0:
		var pocket_pos := Vector3(_pocket_x_m(), _current_lift_m + CARRIAGE_BASE_Y_M + 0.5 * ArenaBuilder.TIRE_THICKNESS_M, 0.0)
		var total_m := maxf(0.1, _base_mass_kg + _carried_tire_mass_kg)
		_effective_com_local_m = (_base_mass_kg * _base_com_local_m + _carried_tire_mass_kg * pocket_pos) / total_m
	else:
		_effective_com_local_m = _base_com_local_m
	center_of_mass = _effective_com_local_m


func _advance_mechanism_actuators(dt: float) -> void:
	var flag_target := 1.0 if _victory_flag_up else 0.0
	_victory_flag_blend = move_toward(_victory_flag_blend, flag_target, 3.5 * dt)
	_sync_victory_flag_transform()
	if _cfg == null or not _cfg.has_pickup:
		_current_lift_m = 0.0
		_current_gate_open = 0.0
		_lift_stalled = false
		_gate_stalled = false
		_last_lift_load_n = 0.0
		return
	_refresh_carried_tire_com()
	var max_lift_n := _resolve_lift_max_force_n()
	var jam_force_n := _detect_carriage_jam_force_n(max_lift_n)
	_last_lift_load_n = _carried_tire_mass_kg * RobotConfig.G_MPS2 + maxf(0.0, _lift_external_load_n) + jam_force_n
	var trying_lift_up := _cmd_lift_target_m > _current_lift_m + 1e-4
	var trying_lift_down := _cmd_lift_target_m < _current_lift_m - 1e-4
	var lift_overloaded := (_last_lift_load_n > max_lift_n) and (trying_lift_up or (trying_lift_down and jam_force_n > 0.0) or _lift_external_load_n > max_lift_n)
	var gate_pinch_n := _detect_gate_pinch_force_n(max_lift_n)
	var gate_load_n := maxf(0.0, _gate_external_load_n) + gate_pinch_n
	var trying_gate_move := absf(_cmd_gate_target_open - _current_gate_open) > 1e-3
	_gate_stalled = (gate_load_n > max_lift_n) and (trying_gate_move or _gate_external_load_n > max_lift_n)
	_lift_stalled = lift_overloaded or _gate_stalled

	if not lift_overloaded:
		_current_lift_m = move_toward(_current_lift_m, _cmd_lift_target_m, LIFT_SPEED_M_S * dt)
	if not _gate_stalled:
		_current_gate_open = move_toward(_current_gate_open, _cmd_gate_target_open, GATE_SPEED_OPEN_S * dt)


func _sync_victory_flag_transform() -> void:
	if _victory_flag_pivot != null and is_instance_valid(_victory_flag_pivot):
		# Stowed horizontally (-84 deg along -X inside 12 in cube) -> upright (0 deg) on final victory lap
		_victory_flag_pivot.rotation = Vector3(0.0, 0.0, lerpf(deg_to_rad(84.0), 0.0, _victory_flag_blend))


func _apply_wheel_dynamics_and_grip(dt: float) -> void:
	if not is_inside_tree():
		return
	var tilt_rad := acos(clampf(global_basis.y.dot(Vector3.UP), -1.0, 1.0))
	var near_surface := absf(global_position.y - _arena_y) < 0.08
	if tilt_rad > deg_to_rad(45.0) or not near_surface:
		_last_drive_forces = {}
		return

	var fwd_dir := global_basis.x
	var up_dir := global_basis.y
	var right_dir := global_basis.z

	var current_v := linear_velocity.dot(fwd_dir)
	var current_w := angular_velocity.dot(up_dir)
	var current_lat := linear_velocity.dot(right_dir)
	var ax_m_s2 := clampf((current_v - _prev_v_m_s) / maxf(1e-4, dt), -25.0, 25.0)
	_prev_v_m_s = current_v

	_refresh_carried_tire_com()
	var eff_mass := _base_mass_kg + _carried_tire_mass_kg

	var mu_eff := _cfg.surface_mu
	if not _hw_noise.is_empty() and not bool(_hw_noise.get("is_nominal", true)):
		mu_eff = maxf(0.05, _cfg.surface_mu * float(_hw_noise.get("surface_mu_scale", 1.0)))

	var dyn_state := {
		"ax_m_s2": ax_m_s2,
		"current_lat_m_s": current_lat,
		"carried_tire_mass_kg": _carried_tire_mass_kg,
		"com_local_m": _effective_com_local_m,
		"prev_duty_l": _prev_duty_lr.x,
		"prev_duty_r": _prev_duty_lr.y,
		"dt": dt,
	}
	var dyn := RobotDynamics.wheel_commands_to_forces(
		_cfg,
		_cmd_v,
		_cmd_w,
		current_v,
		current_w,
		mu_eff,
		_hw_noise,
		dyn_state
	)
	_last_drive_forces = dyn
	_prev_duty_lr = Vector2(float(dyn.get("lagged_duty_l", 0.0)), float(dyn.get("lagged_duty_r", 0.0)))

	# Accumulate electrical energy (mWh) & 1st-order winding thermal rise (delta_T_c)
	_energy_mwh = RobotDynamics.step_energy_mwh(_energy_mwh, float(dyn.get("power_w", 0.0)), dt)
	var r_arm := RobotDynamics.compute_winding_armature_ohm(_cfg)
	_thermal_delta_t_c = RobotDynamics.step_thermal_delta_c(
		_thermal_delta_t_c,
		float(dyn.get("left_current_a", 0.0)),
		float(dyn.get("right_current_a", 0.0)),
		r_arm,
		dt
	)

	var fwd_force := float(dyn.get("forward_force_n", 0.0))
	var yaw_torque := float(dyn.get("yaw_torque_nm", 0.0))

	# Rolling resistance + parking hold when command is zero and nearly at rest
	var roll_n := _cfg.rolling_resistance_coeff * eff_mass * RobotConfig.G_MPS2 * tanh(current_v / 0.03)
	if absf(_cmd_v) < 1e-4 and absf(current_v) < 0.04:
		fwd_force -= current_v * eff_mass * 16.0
	if absf(_cmd_w) < 1e-4 and absf(current_w) < 0.08:
		yaw_torque -= current_w * 0.25

	# Anisotropic lateral wheel grip capped at elliptic friction circle lateral capacity
	var max_lat_force := float(dyn.get("lat_cap_total_n", mu_eff * _cfg.driven_weight_fraction * eff_mass * RobotConfig.G_MPS2))
	var lat_force := clampf(-current_lat * eff_mass * 28.0, -max_lat_force, max_lat_force)

	apply_central_force(fwd_dir * (fwd_force - roll_n) + right_dir * lat_force)
	apply_torque(up_dir * yaw_torque)

	# Spin visual wheels with ground kinematics and advance slipped quadrature encoders
	var wheel_r := maxf(0.005, (_cfg.wheel_diameter_mm * 0.5) * 0.001)
	var half_track := (_cfg.track_mm * 0.5) * 0.001
	var omega_l := (current_v - half_track * current_w) / wheel_r
	var omega_r := (current_v + half_track * current_w) / wheel_r
	var omega_enc_l := float(dyn.get("omega_enc_l", omega_l))
	var omega_enc_r := float(dyn.get("omega_enc_r", omega_r))
	var cpr_x1 := maxf(1.0, float(_cfg.motor_output_cpr) * 0.25)
	_encoder_angles_rad.x += omega_enc_l * dt
	_encoder_angles_rad.y += omega_enc_r * dt
	_encoder_tick_accum.x += (omega_enc_l * dt / TAU) * cpr_x1
	_encoder_tick_accum.y += (omega_enc_r * dt / TAU) * cpr_x1
	var new_tl := int(floor(_encoder_tick_accum.x))
	var new_tr := int(floor(_encoder_tick_accum.y))
	_last_encoder_delta = Vector2(float(new_tl - _encoder_ticks.x), float(new_tr - _encoder_ticks.y))
	_encoder_ticks = Vector2i(new_tl, new_tr)

	_wheel_angles_rad.x = wrapf(_wheel_angles_rad.x + omega_l * dt, -PI, PI)
	_wheel_angles_rad.y = wrapf(_wheel_angles_rad.y + omega_r * dt, -PI, PI)
	if not physics_only:
		if _part_nodes.has("wheel_left") and is_instance_valid(_part_nodes["wheel_left"]):
			(_part_nodes["wheel_left"] as Node3D).rotation = Vector3(0.0, 0.0, -_wheel_angles_rad.x)
		if _part_nodes.has("wheel_right") and is_instance_valid(_part_nodes["wheel_right"]):
			(_part_nodes["wheel_right"] as Node3D).rotation = Vector3(0.0, 0.0, -_wheel_angles_rad.y)
		if _part_nodes.has("roller_scoop") and is_instance_valid(_part_nodes["roller_scoop"]):
			var roller_omega := maxf(2.5, absf(current_v) * 18.0) if (_current_gate_open > 0.15 or absf(current_v) > 0.03) else 0.0
			_roller_angle_rad = wrapf(_roller_angle_rad + roller_omega * dt, -PI, PI)
			(_part_nodes["roller_scoop"] as Node3D).rotation = Vector3(0.0, 0.0, _roller_angle_rad)


func apply_replay_pose(
	pose_in: Vector3,
	wheel_angles: Vector2,
	lift_m: float,
	gate_open: float,
	flag_up: bool
) -> void:
	var wpos := ArenaBuilder.arena_in_to_world(pose_in.x, pose_in.y, 0.0, _arena_y)
	var xf := Transform3D(Basis(Vector3.UP, pose_in.z), wpos)
	transform = xf
	if is_inside_tree():
		global_transform = xf
		PhysicsServer3D.body_set_state(get_rid(), PhysicsServer3D.BODY_STATE_TRANSFORM, xf)
		PhysicsServer3D.body_set_state(get_rid(), PhysicsServer3D.BODY_STATE_LINEAR_VELOCITY, Vector3.ZERO)
		PhysicsServer3D.body_set_state(get_rid(), PhysicsServer3D.BODY_STATE_ANGULAR_VELOCITY, Vector3.ZERO)
	_wheel_angles_rad = wheel_angles
	if _part_nodes.has("wheel_left") and is_instance_valid(_part_nodes["wheel_left"]):
		(_part_nodes["wheel_left"] as Node3D).rotation = Vector3(0.0, 0.0, -_wheel_angles_rad.x)
	if _part_nodes.has("wheel_right") and is_instance_valid(_part_nodes["wheel_right"]):
		(_part_nodes["wheel_right"] as Node3D).rotation = Vector3(0.0, 0.0, -_wheel_angles_rad.y)
	_current_lift_m = clampf(lift_m, 0.0, 0.12)
	_current_gate_open = clampf(gate_open, 0.0, 1.0)
	_victory_flag_up = flag_up
	_victory_flag_blend = 1.0 if flag_up else 0.0
	_sync_victory_flag_transform()
	_sync_mechanism_transforms(true)


func set_exploded_factor(t: float) -> void:
	_exploded_factor = clampf(t, 0.0, 1.0) if is_finite(t) else 0.0
	_apply_exploded_transforms()


func set_sizing_box_visible(vis: bool) -> void:
	_sizing_box_visible = vis
	if _sizing_box != null and is_instance_valid(_sizing_box):
		_sizing_box.visible = vis


func update_ekf_ghost(ekf_pose_in: Vector3, vis: bool) -> void:
	_ekf_pose_in = ekf_pose_in
	_ekf_visible = vis
	if _ekf_ghost != null and is_instance_valid(_ekf_ghost):
		_ekf_ghost.visible = vis
		_sync_ekf_ghost_transform()


func get_physical_contacts(sep_tol_m: float = PHYSICAL_CONTACT_SEP_TOL_M) -> Array[Dictionary]:
	var result: Array[Dictionary] = []
	if not is_inside_tree():
		return result
	var ds := PhysicsServer3D.body_get_direct_state(get_rid())
	if ds == null:
		for b in get_colliding_bodies():
			if is_instance_valid(b):
				var wp := (b as Node3D).global_position if (b is Node3D) else global_position
				result.append({"node": b, "world_pos": wp})
		return result
	for k in range(ds.get_contact_count()):
		var col_obj := ds.get_contact_collider_object(k)
		if not (col_obj is Node) or not is_instance_valid(col_obj):
			continue
		# Filter out Jolt speculative contacts (up to 20 mm air gap); require actual physical touch (<= sep_tol_m).
		var lp := ds.get_contact_local_position(k)
		var cp := ds.get_contact_collider_position(k)
		var nrm := ds.get_contact_local_normal(k)
		var signed_sep := (lp - cp).dot(nrm)
		if signed_sep <= sep_tol_m:
			result.append({"node": col_obj as Node, "world_pos": cp})
	return result


func get_physical_colliding_bodies(sep_tol_m: float = PHYSICAL_CONTACT_SEP_TOL_M) -> Array[Node]:
	var result: Array[Node] = []
	var seen: Dictionary = {}
	for entry in get_physical_contacts(sep_tol_m):
		var col_node := entry["node"] as Node
		if col_node == null or not is_instance_valid(col_node):
			continue
		var oid := col_node.get_instance_id()
		if seen.has(oid):
			continue
		seen[oid] = true
		result.append(col_node)
	return result


func get_state_snapshot() -> Dictionary:
	var pose_in := get_pose_in()
	var b := global_basis if is_inside_tree() else transform.basis
	var v_m_s := linear_velocity.dot(b.x)
	var w_rad_s := angular_velocity.dot(b.y)
	var speed_m_s := Vector2(linear_velocity.x, linear_velocity.z).length()
	var tilt_deg := rad_to_deg(acos(clampf(b.y.dot(Vector3.UP), -1.0, 1.0)))

	var wall_contact := false
	var pit_wall_contact := false
	var vehicle_contact := false
	var human_contact := false
	var red_contact := false
	var blue_contact := false

	if is_inside_tree():
		var ds := PhysicsServer3D.body_get_direct_state(get_rid())
		if ds != null:
			var cc := ds.get_contact_count()
			for k in range(cc):
				var col_obj := ds.get_contact_collider_object(k)
				if not (col_obj is Node) or not is_instance_valid(col_obj):
					continue
				var lp := ds.get_contact_local_position(k)
				var cp := ds.get_contact_collider_position(k)
				var nrm := ds.get_contact_local_normal(k)
				if (lp - cp).dot(nrm) > PHYSICAL_CONTACT_SEP_TOL_M:
					continue
				var col_node := col_obj as Node
				var kind := str(col_node.get_meta("arena_kind", ""))
				if kind == "wall" or kind == "divider":
					var wall_color := str(col_node.get_meta("wall_color", "gray"))
					if wall_color == "black":
						pit_wall_contact = true
					elif wall_color == "split":
						var cp_arena := ArenaBuilder.world_to_arena_in(cp, _arena_y)
						if cp_arena.x > ArenaBuilder.PIT_RACE_SPLIT_X_IN:
							wall_contact = true
						else:
							pit_wall_contact = true
					else:
						wall_contact = true
				elif kind == "plush" or col_node.is_in_group("plush_obstacle"):
					vehicle_contact = true
				elif kind == "human_disc" or col_node.is_in_group("human_obstacle"):
					human_contact = true
				elif kind == "tire":
					var tc := str(col_node.get_meta("tire_color", ""))
					if tc == "red":
						red_contact = true
					elif tc == "blue":
						blue_contact = true
		else:
			for entry in get_physical_contacts(PHYSICAL_CONTACT_SEP_TOL_M):
				var col_node := entry["node"] as Node
				if col_node == null or not is_instance_valid(col_node):
					continue
				var kind := str(col_node.get_meta("arena_kind", ""))
				if kind == "wall" or kind == "divider":
					var wall_color := str(col_node.get_meta("wall_color", "gray"))
					if wall_color == "black":
						pit_wall_contact = true
					elif wall_color == "split":
						var cp_arena := ArenaBuilder.world_to_arena_in(entry["world_pos"] as Vector3, _arena_y)
						if cp_arena.x > ArenaBuilder.PIT_RACE_SPLIT_X_IN:
							wall_contact = true
						else:
							pit_wall_contact = true
					else:
						wall_contact = true
				elif kind == "plush" or col_node.is_in_group("plush_obstacle"):
					vehicle_contact = true
				elif kind == "human_disc" or col_node.is_in_group("human_obstacle"):
					human_contact = true
				elif kind == "tire":
					var tc := str(col_node.get_meta("tire_color", ""))
					if tc == "red":
						red_contact = true
					elif tc == "blue":
						blue_contact = true

	_ensure_tire_contact_cache(pose_in, red_contact, blue_contact)
	red_contact = _tire_cache_red_contact
	var red_pos_in := _tire_cache_red_pos_in
	var red_height_m := _tire_cache_red_height_m
	var red_carried := _tire_cache_red_carried
	blue_contact = _tire_cache_blue_contact
	var blue_pos_in := _tire_cache_blue_pos_in
	var blue_height_m := _tire_cache_blue_height_m
	var blue_carried := _tire_cache_blue_carried
	var blue_in_intake := _tire_cache_blue_in_intake
	var blue_source_box := _tire_cache_blue_source_box

	return {
		"pose_in": pose_in,
		"v_m_s": v_m_s,
		"v_in_s": v_m_s * M_TO_IN,
		"w_rad_s": w_rad_s,
		"speed_m_s": speed_m_s,
		"speed_in_s": speed_m_s * M_TO_IN,
		"tilt_deg": tilt_deg,
		"lift_height_m": _current_lift_m,
		"gate_open": _current_gate_open,
		"wall_contact": wall_contact,
		"pit_wall_contact": pit_wall_contact,
		"vehicle_contact": vehicle_contact,
		"human_contact": human_contact,
		"red_tire_contact": red_contact,
		"red_tire_height_m": red_height_m,
		"red_tire_pos_in": red_pos_in,
		"red_tire_carried": red_carried,
		"blue_tire_contact": blue_contact,
		"blue_tire_height_m": blue_height_m,
		"blue_tire_pos_in": blue_pos_in,
		"blue_tire_carried": blue_carried,
		"blue_tire_in_intake": blue_in_intake,
		"gate_touch": _tire_cache_gate_touch,
		"pocket_sensor_detected": _tire_cache_pocket_detected,
		"pocket_sensor_range_mm": _tire_cache_pocket_range_mm,
		"pocket_sensor_seated": _tire_cache_pocket_seated,
		"chassis_length_in": _cfg.chassis_length_in if _cfg != null else 10.0,
		"blue_tire_source_box": blue_source_box,
		"wheel_angles_rad": _wheel_angles_rad,
		"encoder_angles_rad": _encoder_angles_rad,
		"encoder_ticks": _encoder_ticks,
		"encoder_delta": _last_encoder_delta,
		"energy_mwh": _energy_mwh,
		"thermal_delta_t_c": _thermal_delta_t_c,
		"lift_stalled": _lift_stalled,
		"gate_stalled": _gate_stalled,
		"carried_tire_mass_kg": _carried_tire_mass_kg,
		"com_local_m": _effective_com_local_m,
		"wheel_slip_metrics": {} if physics_only else get_wheel_slip_metrics(),
		"last_drive_forces": {} if physics_only else _last_drive_forces.duplicate(true),
	}


func _resolve_arena_ref() -> ArenaBuilder:
	if _arena_ref != null and is_instance_valid(_arena_ref):
		return _arena_ref
	var p := get_parent()
	if p != null:
		for sibling in p.get_children():
			if sibling is ArenaBuilder and is_instance_valid(sibling):
				_arena_ref = sibling as ArenaBuilder
				return _arena_ref
	return null


func _clear_robot_children() -> void:
	_chassis_colliders.clear()
	_mech_colliders.clear()
	_part_nodes.clear()
	_part_base_pos.clear()
	_part_explode_offset.clear()
	_carriage = null
	_gate = null
	_front_nose_gate_col = null
	_mandrel_shoes.clear()
	_mandrel_shoe_visuals.clear()
	_mandrel_stripper_vis = null
	_onboard_cam_anchor = null
	_sizing_box = null
	_ekf_ghost = null
	_victory_flag_pivot = null

	for ch in get_children():
		remove_child(ch)
		ch.free()


func _build_chassis_colliders() -> void:
	var width_m := _cfg.chassis_width_in * IN_TO_M
	var length_m := _cfg.chassis_length_in * IN_TO_M
	var deck_h := _cfg.deck_height_mm * 0.001
	var wheel_r := (_cfg.wheel_diameter_mm * 0.5) * 0.001
	var half_track := (_cfg.track_mm * 0.5) * 0.001
	var half_intake := 0.5 * (_cfg.intake_width_mm * 0.001)

	# Drive wheel ground-contact spheres (radius <= 12 mm and z clamped so spheres stay strictly inside
	# the chassis envelope instead of bulging past wheel sidewalls; RobotDynamics governs drive & grip)
	var wheel_contact_r := minf(wheel_r, 0.012)
	var wheel_sphere_z := minf(half_track, maxf(0.020, 0.5 * width_m - wheel_contact_r))
	for side in [-1.0, 1.0]:
		var wcs := CollisionShape3D.new()
		wcs.name = "Col_Wheel_%s" % ("L" if side < 0.0 else "R")
		var wsp := SphereShape3D.new()
		wsp.radius = wheel_contact_r
		wcs.shape = wsp
		wcs.position = Vector3(0.0, wheel_contact_r, side * wheel_sphere_z)
		add_child(wcs)
		_chassis_colliders.append(wcs)

	# Rear ball caster
	var ccs := CollisionShape3D.new()
	ccs.name = "Col_CasterRear"
	var csp := SphereShape3D.new()
	csp.radius = 0.012
	ccs.shape = csp
	ccs.position = Vector3(-0.40 * length_m, 0.012, 0.0)
	add_child(ccs)
	_chassis_colliders.append(ccs)

	# Front support skids/caster (clear of central intake & pit rails when pickup equipped)
	if _cfg.has_pickup:
		var skid_z := clampf(maxf(0.068, half_intake + 0.008), 0.065, 0.45 * width_m)
		var skid_x := 0.38 * length_m
		if _cfg.chassis_shape == "round" and width_m < 0.240:
			# Keep front support skids strictly inside compact (<9.5 in) circular decks while staying clear of 52 mm rails
			var max_r := maxf(0.055, 0.5 * width_m - 0.012)
			skid_z = minf(skid_z, minf(0.072, max_r - 0.015))
			skid_x = minf(skid_x, sqrt(maxf(0.0, max_r * max_r - skid_z * skid_z)))
		for side in [-1.0, 1.0]:
			var scs := CollisionShape3D.new()
			scs.name = "Col_FrontSkid_%s" % ("L" if side < 0.0 else "R")
			var ssp := SphereShape3D.new()
			ssp.radius = 0.010
			scs.shape = ssp
			scs.position = Vector3(skid_x, 0.010, side * skid_z)
			add_child(scs)
			_chassis_colliders.append(scs)
	else:
		var fcs := CollisionShape3D.new()
		fcs.name = "Col_CasterFront"
		var fsp := SphereShape3D.new()
		fsp.radius = 0.012
		fcs.shape = fsp
		fcs.position = Vector3(0.40 * length_m, 0.012, 0.0)
		add_child(fcs)
		_chassis_colliders.append(fcs)

	# Main chassis hull collider (preserves open front tire bay across full 0..0.12 m lift while blocking 1.0 in dividers)
	var half_len := 0.5 * length_m
	var half_wid := 0.5 * width_m
	var side_z := clampf(half_intake - 0.018, 0.044, 0.052 if width_m < 0.240 else 0.074)
	var skirt_h := 0.080
	var skirt_y := FRONT_SKIRT_CLEARANCE_M + 0.5 * skirt_h

	if not _cfg.has_pickup:
		if _cfg.chassis_shape == "round":
			var ucs := CollisionShape3D.new()
			ucs.name = "Col_ChassisRoundDeck"
			var ucyl := CylinderShape3D.new()
			ucyl.radius = half_wid
			ucyl.height = 0.060
			ucs.shape = ucyl
			ucs.position = Vector3(0.0, FRONT_SKIRT_CLEARANCE_M + 0.030, 0.0)
			add_child(ucs)
			_chassis_colliders.append(ucs)
		else:
			var ucs := CollisionShape3D.new()
			ucs.name = "Col_ChassisSquareDeck"
			var ubox := BoxShape3D.new()
			ubox.size = Vector3(length_m, 0.060, width_m)
			ucs.shape = ubox
			ucs.position = Vector3(0.0, FRONT_SKIRT_CLEARANCE_M + 0.030, 0.0)
			add_child(ucs)
			_chassis_colliders.append(ucs)
		return

	var pocket_x := _pocket_x_m()
	var backstop_x := pocket_x - 0.044
	var gate_x := pocket_x + 0.042
	var pocket_rear_x := minf(0.035, minf(backstop_x - 0.003, half_len - 0.020))
	var wing_inner_z := side_z + 0.006

	if _cfg.chassis_shape == "round":
		var rear_cyl_r := minf(half_wid, 0.5 * (half_len + pocket_rear_x))
		var rear_cx := -half_len + rear_cyl_r
		var ucs := CollisionShape3D.new()
		ucs.name = "Col_ChassisRoundDeck"
		var ucyl := CylinderShape3D.new()
		ucyl.radius = rear_cyl_r
		ucyl.height = skirt_h
		ucs.shape = ucyl
		ucs.position = Vector3(rear_cx, skirt_y, 0.0)
		add_child(ucs)
		_chassis_colliders.append(ucs)

		var side_half_x := 0.42 * half_len
		var chord_z := sqrt(maxf(0.0, half_wid * half_wid - side_half_x * side_half_x))
		var pod_inner_z := maxf(rear_cyl_r, wing_inner_z)
		var pod_front_x := minf(side_half_x, pocket_rear_x) if width_m < 0.240 else side_half_x
		var pod_rear_x := -side_half_x
		if chord_z > pod_inner_z + 0.004 and pod_front_x > pod_rear_x + 0.006:
			var pod_w := chord_z - pod_inner_z
			var pod_cz := pod_inner_z + 0.5 * pod_w
			var pod_len := pod_front_x - pod_rear_x
			var pod_cx := 0.5 * (pod_rear_x + pod_front_x)
			for side in [-1.0, 1.0]:
				var pcs := CollisionShape3D.new()
				pcs.name = "Col_ChassisRoundSide_%s" % ("L" if side < 0.0 else "R")
				var pbox := BoxShape3D.new()
				pbox.size = Vector3(pod_len, skirt_h, pod_w)
				pcs.shape = pbox
				pcs.position = Vector3(pod_cx, skirt_y, side * pod_cz)
				add_child(pcs)
				_chassis_colliders.append(pcs)

		if half_wid > wing_inner_z + 0.006:
			var wing_outer_z := minf(half_wid * 0.85, wing_inner_z + 0.036)
			var wing_front_x := minf(half_len, sqrt(maxf(0.0, half_wid * half_wid - wing_outer_z * wing_outer_z)))
			if wing_front_x > pocket_rear_x + 0.006:
				var wlen := wing_front_x - pocket_rear_x
				var wcx := 0.5 * (pocket_rear_x + wing_front_x)
				var ww := wing_outer_z - wing_inner_z
				var wcz := wing_inner_z + 0.5 * ww
				for side in [-1.0, 1.0]:
					var wcs := CollisionShape3D.new()
					wcs.name = "Col_FrontWing_%s" % ("L" if side < 0.0 else "R")
					var wbox := BoxShape3D.new()
					wbox.size = Vector3(wlen, skirt_h, ww)
					wcs.shape = wbox
					wcs.position = Vector3(wcx, skirt_y, side * wcz)
					add_child(wcs)
					_chassis_colliders.append(wcs)
	else:
		var rear_len := maxf(0.02, half_len + pocket_rear_x)
		var rear_cx := 0.5 * (-half_len + pocket_rear_x)
		var ucs := CollisionShape3D.new()
		ucs.name = "Col_ChassisSquareDeck"
		var ubox := BoxShape3D.new()
		ubox.size = Vector3(rear_len, skirt_h, width_m)
		ucs.shape = ubox
		ucs.position = Vector3(rear_cx, skirt_y, 0.0)
		add_child(ucs)
		_chassis_colliders.append(ucs)

		if half_wid > wing_inner_z + 0.004 and half_len > pocket_rear_x + 0.004:
			var wing_len := half_len - pocket_rear_x
			var wing_cx := 0.5 * (pocket_rear_x + half_len)
			var wing_w := half_wid - wing_inner_z
			var wing_cz := wing_inner_z + 0.5 * wing_w
			for side in [-1.0, 1.0]:
				var wcs := CollisionShape3D.new()
				wcs.name = "Col_FrontWing_%s" % ("L" if side < 0.0 else "R")
				var wbox := BoxShape3D.new()
				wbox.size = Vector3(wing_len, skirt_h, wing_w)
				wcs.shape = wbox
				wcs.position = Vector3(wing_cx, skirt_y, side * wing_cz)
				add_child(wcs)
				_chassis_colliders.append(wcs)

	var mech_id := _resolve_pickup_mechanism()
	if mech_id == "fork_and_54mm_gate" or mech_id == "compliant_roller_scoop":
		# Front gate nose blocker: clears 14 mm pit rails (y >= 18 mm) and blocks 1.0 in (25.4 mm) dividers at front face.
		# On compact round decks (< 9.5 in), clamp chord half-width inside circular radius so nose corners never protrude.
		var compact_round_nose := _cfg.chassis_shape == "round" and width_m < 0.240
		var nose_x := minf(gate_x, half_len - (0.004 if compact_round_nose else 0.002))
		var nose_half_z := side_z + 0.006
		if compact_round_nose:
			var chord_lim := sqrt(maxf(0.0001, half_wid * half_wid - (nose_x + 0.003) * (nose_x + 0.003)))
			nose_half_z = minf(nose_half_z, maxf(0.014, chord_lim))
		_front_nose_gate_col = CollisionShape3D.new()
		_front_nose_gate_col.name = "Col_FrontNoseGate"
		var ng_box := BoxShape3D.new()
		ng_box.size = Vector3(0.006, 0.046, 2.0 * nose_half_z)
		_front_nose_gate_col.shape = ng_box
		_front_nose_gate_col.position = Vector3(nose_x, FRONT_SKIRT_CLEARANCE_M + 0.023, 0.0)
		add_child(_front_nose_gate_col)
		_chassis_colliders.append(_front_nose_gate_col)


func _build_visual_parts() -> void:
	var width_m := _cfg.chassis_width_in * IN_TO_M
	var length_m := _cfg.chassis_length_in * IN_TO_M
	var deck_h := _cfg.deck_height_mm * 0.001
	var wheel_r := (_cfg.wheel_diameter_mm * 0.5) * 0.001
	var wheel_w := _cfg.wheel_width_mm * 0.001
	var half_track := (_cfg.track_mm * 0.5) * 0.001
	var motor_d := _cfg.motor_d_mm * 0.001
	var motor_l := _cfg.motor_l_mm * 0.001
	var hub_off := _cfg.hub_offset_mm * 0.001

	# 1. Deck plate
	var deck_asset := "robot_chassis_round10" if _cfg.chassis_shape == "round" else "robot_chassis_square10"
	var deck_shape := "cylinder" if _cfg.chassis_shape == "round" else "box"
	var deck_vis := _asset_library.instantiate_visual(
		deck_asset,
		Vector3(length_m, 0.008, width_m),
		Color.html("#2f3742"),
		"medium",
		deck_shape,
		0.45,
		0.25
	)
	_register_part(self, "deck", deck_vis, Vector3(0.0, deck_h, 0.0), Vector3(0.0, 0.06, 0.0))

	# 2. Risers / Upper electronics deck
	var risers_vis := _asset_library.instantiate_visual(
		"chassis_risers",
		Vector3(0.11, 0.036, 0.14),
		Color.html("#4a5568"),
		"medium",
		"box",
		0.5,
		0.3
	)
	_register_part(self, "risers", risers_vis, Vector3(-0.04, deck_h + 0.008, 0.0), Vector3(0.0, 0.028, 0.0))

	var elec_vis := _asset_library.instantiate_visual(
		"electronics_pack",
		Vector3(0.10, 0.024, 0.12),
		Color.html("#1e4e79"),
		"medium",
		"box",
		0.42,
		0.15
	)
	_register_part(self, "electronics", elec_vis, Vector3(-0.04, deck_h + 0.044, 0.0), Vector3(-0.03, 0.11, 0.0))

	# 3. Left & right 37Dx70L gearmotors, hubs, and wheels
	var motor_z_center := maxf(0.020, half_track - hub_off - 0.5 * motor_l)
	for side_key in ["left", "right"]:
		var sign := -1.0 if side_key == "left" else 1.0
		var m_vis := _asset_library.instantiate_visual(
			"motor_37d70l_16mm",
			Vector3(motor_d, motor_l, motor_d),
			Color.html("#8d99ae"),
			"medium",
			"cylinder",
			0.35,
			0.75
		)
		# CylinderMesh along Y; rotate around X by +90 deg maps +Y_vis -> +Z_wrap, so center along Z
		var m_wrap := Node3D.new()
		m_wrap.name = "Part_motor_%s" % side_key
		m_vis.position = Vector3(0.0, 0.0, -0.5 * motor_l)
		m_vis.rotation = Vector3(PI * 0.5, 0.0, 0.0)
		m_wrap.add_child(m_vis)
		_register_part(self, "motor_%s" % side_key, m_wrap, Vector3(0.0, wheel_r, sign * motor_z_center), Vector3(0.0, 0.0, sign * 0.075))

		var h_vis := _asset_library.instantiate_visual(
			"wheel_hub",
			Vector3(0.024, 0.012, 0.024),
			Color.html("#adb5bd"),
			"medium",
			"cylinder",
			0.3,
			0.8
		)
		var h_wrap := Node3D.new()
		h_wrap.name = "Part_hub_%s" % side_key
		h_vis.position = Vector3(0.0, 0.0, -0.006)
		h_vis.rotation = Vector3(PI * 0.5, 0.0, 0.0)
		h_wrap.add_child(h_vis)
		_register_part(self, "hub_%s" % side_key, h_wrap, Vector3(0.0, wheel_r, sign * (half_track - 0.012)), Vector3(0.0, 0.0, sign * 0.115))

		var wheel_asset := "wheel_80mm"
		if _cfg.wheel_id == "60mm_high_grip":
			wheel_asset = "wheel_60mm"
		elif _cfg.wheel_id == "90mm_wide":
			wheel_asset = "wheel_90mm"
		var w_vis := _asset_library.instantiate_visual(
			wheel_asset,
			Vector3(wheel_r * 2.0, wheel_w, wheel_r * 2.0),
			Color.html("#1f242b"),
			"medium",
			"cylinder",
			0.78,
			0.05
		)
		var w_wrap := Node3D.new()
		w_wrap.name = "Part_wheel_%s" % side_key
		w_vis.position = Vector3(0.0, 0.0, -0.5 * wheel_w)
		w_vis.rotation = Vector3(PI * 0.5, 0.0, 0.0)
		w_wrap.add_child(w_vis)
		_register_part(self, "wheel_%s" % side_key, w_wrap, Vector3(0.0, wheel_r, sign * half_track), Vector3(0.0, 0.0, sign * 0.155))

	# 4. Rear ball caster
	var caster_vis := _asset_library.instantiate_visual(
		"ball_caster",
		Vector3(0.024, 0.024, 0.024),
		Color.html("#cfd4da"),
		"medium",
		"sphere",
		0.25,
		0.85
	)
	_register_part(self, "caster_rear", caster_vis, Vector3(-0.40 * length_m, 0.0, 0.0), Vector3(-0.06, -0.025, 0.0))

	# 5. Sensor suite (ToF bar, camera mast, flag servo)
	var half_len_vis := 0.5 * length_m
	var sensor_h_m := _cfg.sensor_height_in * IN_TO_M
	if _cfg.tof_ray_count > 0 or _cfg.has_reflectance:
		var sbar_vis := _asset_library.instantiate_visual(
			"sensor_bar_tof_cam",
			Vector3(0.018, 0.016, 0.12),
			Color.html("#1b9aaa"),
			"medium",
			"box",
			0.45,
			0.15
		)
		_register_part(self, "sensor_bar", sbar_vis, Vector3(minf(0.105, half_len_vis - 0.020), sensor_h_m, 0.0), Vector3(0.10, 0.09, 0.0))

	if _cfg.has_camera:
		var cam_vis := _asset_library.instantiate_visual(
			"camera_module",
			Vector3(0.024, 0.026, 0.032),
			Color.html("#0f172a"),
			"medium",
			"box",
			0.35,
			0.25
		)
		_register_part(self, "camera_mast", cam_vis, Vector3(minf(4.5 * IN_TO_M, half_len_vis - 0.012), sensor_h_m + 0.016, 0.0), Vector3(0.08, 0.15, 0.0))

	var flag_servo_vis := _asset_library.instantiate_visual(
		"flag_servo",
		Vector3(0.024, 0.030, 0.016),
		Color.html("#2ec4b6"),
		"medium",
		"box",
		0.45,
		0.15
	)
	_register_part(self, "flag_servo", flag_servo_vis, Vector3(-0.085, deck_h + 0.068, 0.045), Vector3(-0.07, 0.13, 0.04))

	# Visual-only school/victory flag mast mounted on flag_servo (raises on final lap for GM2 +25 pts; zero colliders)
	_victory_flag_pivot = Node3D.new()
	_victory_flag_pivot.name = "VictoryFlagPivot"
	_victory_flag_pivot.position = Vector3(0.0, 0.028, 0.0)
	var pole_mi := MeshInstance3D.new()
	pole_mi.name = "VictoryFlagPole"
	var pole_mesh := BoxMesh.new()
	pole_mesh.size = Vector3(0.004, 0.110, 0.004)
	pole_mi.mesh = pole_mesh
	pole_mi.position = Vector3(0.0, 0.055, 0.0)
	var pole_mat := StandardMaterial3D.new()
	pole_mat.albedo_color = Color.html("#d8dee9")
	pole_mat.roughness = 0.35
	pole_mat.metallic = 0.70
	pole_mat.vertex_color_use_as_albedo = false
	pole_mi.material_override = pole_mat
	_victory_flag_pivot.add_child(pole_mi)

	var pennant_mi := MeshInstance3D.new()
	pennant_mi.name = "VictoryFlagPennant"
	var pen_mesh := BoxMesh.new()
	pen_mesh.size = Vector3(0.052, 0.032, 0.003)
	pennant_mi.mesh = pen_mesh
	pennant_mi.position = Vector3(-0.026, 0.092, 0.0)
	var pen_mat := StandardMaterial3D.new()
	pen_mat.albedo_color = Color.html("#1d4ed8")
	pen_mat.roughness = 0.65
	pen_mat.metallic = 0.0
	pen_mat.vertex_color_use_as_albedo = false
	pennant_mi.material_override = pen_mat
	_victory_flag_pivot.add_child(pennant_mi)

	var stripe_mi := MeshInstance3D.new()
	stripe_mi.name = "VictoryFlagStripe"
	var str_mesh := BoxMesh.new()
	str_mesh.size = Vector3(0.053, 0.010, 0.0036)
	stripe_mi.mesh = str_mesh
	stripe_mi.position = Vector3(-0.026, 0.092, 0.0)
	var str_mat := StandardMaterial3D.new()
	str_mat.albedo_color = Color.html("#dc2626")
	str_mat.roughness = 0.65
	str_mat.metallic = 0.0
	str_mat.vertex_color_use_as_albedo = false
	stripe_mi.material_override = str_mat
	_victory_flag_pivot.add_child(stripe_mi)

	flag_servo_vis.add_child(_victory_flag_pivot)
	_sync_victory_flag_transform()


func _build_mechanism() -> void:
	if not _cfg.has_pickup:
		return

	var deck_h := _cfg.deck_height_mm * 0.001
	var mast_h := maxf(0.12, _cfg.mechanism_height_in * IN_TO_M - deck_h)
	var pocket_x := _pocket_x_m()
	var backstop_x := pocket_x - 0.044
	var gate_x := pocket_x + 0.042

	# Mast mounted on chassis
	if not physics_only:
		var mast_vis := _asset_library.instantiate_visual(
			"lift_mast_assembly",
			Vector3(0.024, mast_h, 0.068),
			Color.html("#6c757d"),
			"medium",
			"box",
			0.45,
			0.55
		)
		_register_part(self, "mast", mast_vis, Vector3(minf(0.028, backstop_x - 0.010), deck_h + 0.008, 0.0), Vector3(0.06, 0.11, 0.0))

	# Articulated Lift Carriage (AnimatableBody3D — zero pickup weld!)
	_carriage = AnimatableBody3D.new()
	_carriage.name = "LiftCarriage"
	_carriage.top_level = true
	_carriage.sync_to_physics = true
	_carriage.collision_layer = ArenaBuilder.LAYER_MECHANISM
	_carriage.collision_mask = ArenaBuilder.LAYER_TIRE

	var mech_id := _resolve_pickup_mechanism()
	var fork_phys := PhysicsMaterial.new()
	if mech_id == "bore_mandrel_fork":
		fork_phys.friction = 0.02
	elif mech_id == "beveled_wedge_roller_scoop":
		fork_phys.friction = 0.04
	else:
		fork_phys.friction = 0.12
	fork_phys.bounce = 0.0
	_carriage.physics_material_override = fork_phys

	var half_intake := 0.5 * (_cfg.intake_width_mm * 0.001)
	var side_z := clampf(half_intake - 0.018, 0.044, 0.052 if (_cfg.chassis_width_in * IN_TO_M) < 0.240 else 0.074)

	if mech_id == "beveled_wedge_roller_scoop":
		# Bare-floor preset: 10 deg front tapered 1.2 mm spring-steel wedge (1.5 mm toe skim) + flat rear pocket cradle + active kinematic intake/eject roller + gate-coupled top bore finger
		var bevel_rad := deg_to_rad(WEDGE_BEVEL_DEG)
		var wedge_len := 0.044
		var wedge_thick := WEDGE_THICK_M
		var wedge_w := clampf(side_z * 1.4, 0.056, 0.110)
		var toe_offset_y := (0.5 * wedge_len) * sin(-bevel_rad) - (0.5 * wedge_thick) * cos(bevel_rad)
		var wedge_local_y := (WEDGE_TOE_SKIM_M - CARRIAGE_BASE_Y_M) - toe_offset_y
		var wedge_crest_top_y := wedge_local_y + (0.5 * wedge_len) * sin(bevel_rad) + (0.5 * wedge_thick) * cos(bevel_rad)

		var wcs := CollisionShape3D.new()
		wcs.name = "Col_BeveledWedgeScoop"
		var wbox := BoxShape3D.new()
		wbox.size = Vector3(wedge_len, wedge_thick, wedge_w)
		wcs.shape = wbox
		wcs.position = Vector3(pocket_x + 0.018, wedge_local_y, 0.0)
		wcs.rotation = Vector3(0.0, 0.0, -bevel_rad)
		wcs.set_meta("bevel_deg", WEDGE_BEVEL_DEG)
		wcs.set_meta("toe_skim_mm", WEDGE_TOE_SKIM_M * 1000.0)
		_carriage.add_child(wcs)
		_mech_colliders.append(wcs)

		var cradle_thick := 0.006
		var ccs_w := CollisionShape3D.new()
		ccs_w.name = "Col_WedgeCradle"
		var cwbox := BoxShape3D.new()
		cwbox.size = Vector3(0.044, cradle_thick, wedge_w)
		ccs_w.shape = cwbox
		ccs_w.position = Vector3(pocket_x - 0.022, wedge_crest_top_y - 0.5 * cradle_thick, 0.0)
		_carriage.add_child(ccs_w)
		_mech_colliders.append(ccs_w)

		var bcs := CollisionShape3D.new()
		bcs.name = "Col_WedgeBackstop"
		var bbox := BoxShape3D.new()
		bbox.size = Vector3(0.006, 0.042, side_z * 2.0 + 0.006)
		bcs.shape = bbox
		bcs.position = Vector3(backstop_x, 0.024, 0.0)
		_carriage.add_child(bcs)
		_mech_colliders.append(bcs)

		for side in [-1.0, 1.0]:
			var scs := CollisionShape3D.new()
			scs.name = "Col_WedgeSide_%s" % ("L" if side < 0.0 else "R")
			var sbox := BoxShape3D.new()
			sbox.size = Vector3(0.088, 0.042, 0.006)
			scs.shape = sbox
			scs.position = Vector3(pocket_x + 0.002, 0.024, side * side_z)
			_carriage.add_child(scs)
			_mech_colliders.append(scs)

		if not physics_only:
			if _asset_library != null and _asset_library.get_visual_tier() == "tier1" and _asset_library.has_tier1_asset("beveled_wedge_scoop"):
				var wedge_vis := _asset_library.instantiate_visual(
					"beveled_wedge_scoop",
					Vector3(0.088, 0.042, side_z * 2.0 + 0.006),
					Color.html("#f59e0b"),
					"medium",
					"box",
					0.38,
					0.55
				)
				_register_part(_carriage, "wedge_scoop", wedge_vis, Vector3(pocket_x + 0.002, 0.002, 0.0), Vector3(0.14, 0.04, 0.0))
			else:
				var wedge_wrap := Node3D.new()
				wedge_wrap.name = "BeveledWedgeVisualRoot"
				wedge_wrap.set_meta("asset_id", "beveled_wedge_scoop")
				wedge_wrap.set_meta("visual_tier", "tier0")
				var wmat := StandardMaterial3D.new()
				wmat.albedo_color = Color.html("#f59e0b")
				wmat.roughness = 0.38
				wmat.metallic = 0.55
				var wedge_vis := MeshInstance3D.new()
				wedge_vis.name = "BeveledWedgeVisual"
				var wmesh := BoxMesh.new()
				wmesh.size = Vector3(wedge_len, wedge_thick, wedge_w)
				wedge_vis.mesh = wmesh
				wedge_vis.rotation = Vector3(0.0, 0.0, -bevel_rad)
				wedge_vis.material_override = wmat
				wedge_wrap.add_child(wedge_vis)
				var cradle_vis := MeshInstance3D.new()
				cradle_vis.name = "WedgeCradleVisual"
				var crmesh := BoxMesh.new()
				crmesh.size = Vector3(0.044, cradle_thick, wedge_w)
				cradle_vis.mesh = crmesh
				cradle_vis.position = Vector3(-0.040, (wedge_crest_top_y - 0.5 * cradle_thick) - wedge_local_y, 0.0)
				cradle_vis.material_override = wmat
				wedge_wrap.add_child(cradle_vis)
				_register_part(_carriage, "wedge_scoop", wedge_wrap, Vector3(pocket_x + 0.018, wedge_local_y, 0.0), Vector3(0.14, 0.04, 0.0))
		add_child(_carriage)

		_gate = AnimatableBody3D.new()
		_gate.name = "FrontRetentionGate"
		_gate.top_level = true
		_gate.sync_to_physics = true
		_gate.collision_layer = ArenaBuilder.LAYER_MECHANISM
		_gate.collision_mask = ArenaBuilder.LAYER_TIRE

		var roller_x := gate_x + 0.004
		var rcs := CollisionShape3D.new()
		rcs.name = "Col_CompliantRoller"
		var rcyl := CylinderShape3D.new()
		rcyl.radius = 0.011
		rcyl.height = side_z * 2.0
		rcs.shape = rcyl
		rcs.position = Vector3(roller_x, 0.029, 0.0)
		rcs.rotation = Vector3(PI * 0.5, 0.0, 0.0)
		_gate.add_child(rcs)
		_mech_colliders.append(rcs)

		# Gate-coupled top bore engagement finger (drops into Ø40.30 mm bore when closed; clears when open >= 0.50)
		var fcs_b := CollisionShape3D.new()
		fcs_b.name = "Col_WedgeBoreFinger"
		var fcyl := CylinderShape3D.new()
		fcyl.radius = 0.0095
		fcyl.height = 0.020
		fcs_b.shape = fcyl
		fcs_b.position = Vector3(pocket_x, 0.026, 0.0)
		_gate.add_child(fcs_b)
		_mech_colliders.append(fcs_b)

		if not physics_only:
			var r_wrap := Node3D.new()
			r_wrap.name = "Part_roller_scoop"
			var scoop_vis := _asset_library.instantiate_visual(
				"roller_scoop_intake",
				Vector3(0.022, side_z * 2.0, 0.022),
				Color.html("#10b981"),
				"medium",
				"cylinder",
				0.68,
				0.08
			)
			scoop_vis.position = Vector3(0.0, -side_z, 0.0)
			var r_inner := Node3D.new()
			r_inner.rotation = Vector3(PI * 0.5, 0.0, 0.0)
			r_inner.add_child(scoop_vis)
			r_wrap.add_child(r_inner)
			_register_part(_gate, "roller_scoop", r_wrap, Vector3(roller_x, 0.029, 0.0), Vector3(0.18, 0.06, 0.0))

			var finger_vis := MeshInstance3D.new()
			finger_vis.name = "WedgeBoreFingerVisual"
			var fmesh := CylinderMesh.new()
			fmesh.top_radius = 0.0095
			fmesh.bottom_radius = 0.0075
			fmesh.height = 0.020
			fmesh.radial_segments = 16
			finger_vis.mesh = fmesh
			var fmat := StandardMaterial3D.new()
			fmat.albedo_color = Color.html("#38bdf8")
			fmat.roughness = 0.32
			fmat.metallic = 0.60
			finger_vis.material_override = fmat
			_register_part(_gate, "wedge_bore_finger", finger_vis, Vector3(pocket_x, 0.026, 0.0), Vector3(0.14, 0.09, 0.0))
		add_child(_gate)
		return

	if mech_id == "bore_mandrel_fork":
		# Bare-floor preset: inverted overhead mandrel (Col_MandrelCollar on top, Ø34 mm Col_MandrelPin hanging downward into Ø40.30 mm bore) + 3 retractable radial bore-catch shoes
		var collar_r := 0.5 * MANDREL_COLLAR_DIAMETER_M
		var collar_h := 0.004
		var pin_r := 0.5 * MANDREL_PIN_DIAMETER_M
		var pin_base_h := 0.018
		var pin_tip_h := 0.010

		var ccs := CollisionShape3D.new()
		ccs.name = "Col_MandrelCollar"
		var ccyl := CylinderShape3D.new()
		ccyl.radius = collar_r
		ccyl.height = collar_h
		ccs.shape = ccyl
		ccs.position = Vector3(pocket_x, 0.034, 0.0)
		_carriage.add_child(ccs)
		_mech_colliders.append(ccs)

		var pcs := CollisionShape3D.new()
		pcs.name = "Col_MandrelPin"
		var pcyl := CylinderShape3D.new()
		pcyl.radius = pin_r
		pcyl.height = 0.010
		pcs.shape = pcyl
		pcs.position = Vector3(pocket_x, 0.027, 0.0)
		_carriage.add_child(pcs)
		_mech_colliders.append(pcs)

		var ccs_chamfer := CollisionShape3D.new()
		ccs_chamfer.name = "Col_MandrelChamfer"
		var ch_cyl := CylinderShape3D.new()
		ch_cyl.radius = 0.0095
		ch_cyl.height = 0.007
		ccs_chamfer.shape = ch_cyl
		ccs_chamfer.position = Vector3(pocket_x, 0.0185, 0.0)
		_carriage.add_child(ccs_chamfer)
		_mech_colliders.append(ccs_chamfer)

		var tcs := CollisionShape3D.new()
		tcs.name = "Col_MandrelPinTip"
		var tcyl := CylinderShape3D.new()
		tcyl.radius = 0.0045
		tcyl.height = 0.010
		tcs.shape = tcyl
		tcs.position = Vector3(pocket_x, 0.010, 0.0)
		_carriage.add_child(tcs)
		_mech_colliders.append(tcs)

		if not physics_only:
			if _asset_library != null and _asset_library.get_visual_tier() == "tier1" and _asset_library.has_tier1_asset("bore_mandrel_assembly"):
				var mandrel_vis := _asset_library.instantiate_visual(
					"bore_mandrel_assembly",
					Vector3(0.100, 0.0393, MANDREL_COLLAR_DIAMETER_M),
					Color.html("#38bdf8"),
					"medium",
					"cylinder",
					0.32,
					0.68
				)
				_register_part(_carriage, "forks", mandrel_vis, Vector3(pocket_x - 0.020, 0.004, 0.0), Vector3(0.12, 0.08, 0.0))
				var collar_anchor := Node3D.new()
				collar_anchor.name = "MandrelCollarAnchor"
				collar_anchor.set_meta("asset_id", "bore_mandrel_assembly")
				collar_anchor.set_meta("visual_tier", "tier1")
				_register_part(_carriage, "mandrel_collar", collar_anchor, Vector3(pocket_x, 0.034, 0.0), Vector3(0.12, 0.08, 0.0))
				var pin_anchor := Node3D.new()
				pin_anchor.name = "MandrelPinAnchor"
				pin_anchor.set_meta("asset_id", "bore_mandrel_assembly")
				pin_anchor.set_meta("visual_tier", "tier1")
				_register_part(_carriage, "mandrel_pin", pin_anchor, Vector3(pocket_x, 0.018, 0.0), Vector3(0.12, 0.05, 0.0))
			else:
				var collar_vis := MeshInstance3D.new()
				collar_vis.name = "MandrelCollarVisual"
				collar_vis.set_meta("asset_id", "bore_mandrel_assembly")
				collar_vis.set_meta("visual_tier", "tier0")
				var cmesh := CylinderMesh.new()
				cmesh.top_radius = collar_r
				cmesh.bottom_radius = collar_r
				cmesh.height = collar_h
				cmesh.radial_segments = 24
				collar_vis.mesh = cmesh
				var mmat := StandardMaterial3D.new()
				mmat.albedo_color = Color.html("#38bdf8")
				mmat.roughness = 0.35
				mmat.metallic = 0.65
				collar_vis.material_override = mmat
				_register_part(_carriage, "mandrel_collar", collar_vis, Vector3(pocket_x, 0.034, 0.0), Vector3(0.12, 0.08, 0.0))

				var pin_vis := MeshInstance3D.new()
				pin_vis.name = "MandrelPinVisual"
				pin_vis.set_meta("asset_id", "bore_mandrel_assembly")
				pin_vis.set_meta("visual_tier", "tier0")
				var pmesh := CylinderMesh.new()
				pmesh.top_radius = pin_r
				pmesh.bottom_radius = 0.0095
				pmesh.height = pin_base_h + pin_tip_h
				pmesh.radial_segments = 24
				pin_vis.mesh = pmesh
				var pmat := StandardMaterial3D.new()
				pmat.albedo_color = Color.html("#f59e0b")
				pmat.roughness = 0.30
				pmat.metallic = 0.70
				pin_vis.material_override = pmat
				_register_part(_carriage, "mandrel_pin", pin_vis, Vector3(pocket_x, 0.018, 0.0), Vector3(0.12, 0.05, 0.0))

				var arm_vis := MeshInstance3D.new()
				arm_vis.name = "MandrelArmVisual"
				arm_vis.set_meta("asset_id", "bore_mandrel_assembly")
				arm_vis.set_meta("visual_tier", "tier0")
				var amesh := BoxMesh.new()
				amesh.size = Vector3(0.068, 0.005, 0.026)
				arm_vis.mesh = amesh
				arm_vis.material_override = mmat
				_register_part(_carriage, "forks", arm_vis, Vector3(pocket_x - 0.022, 0.0385, 0.0), Vector3(0.10, 0.09, 0.0))

		add_child(_carriage)

		# Retractable 3-jaw radial bore-catch shoes (gate_open=0.0 deployed inside bore; gate_open=1.0 retracted inside Ø34 mm pin)
		_gate = AnimatableBody3D.new()
		_gate.name = "MandrelBoreCatchShoes"
		_gate.top_level = true
		_gate.sync_to_physics = true
		_gate.collision_layer = ArenaBuilder.LAYER_MECHANISM
		_gate.collision_mask = ArenaBuilder.LAYER_TIRE
		var shoe_phys := PhysicsMaterial.new()
		shoe_phys.friction = 1.6
		shoe_phys.bounce = 0.0
		_gate.physics_material_override = shoe_phys

		var shoe_mat: StandardMaterial3D = null
		if not physics_only:
			shoe_mat = StandardMaterial3D.new()
			shoe_mat.albedo_color = Color.html("#10b981")
			shoe_mat.roughness = 0.65
			shoe_mat.metallic = 0.15

		for si in range(3):
			var ang := float(si) * (TAU / 3.0)
			var scs_m := CollisionShape3D.new()
			scs_m.name = "Col_MandrelShoe_%d" % si
			var sbox_m := BoxShape3D.new()
			sbox_m.size = Vector3(0.006, 0.010, 0.010)
			scs_m.shape = sbox_m
			scs_m.position = Vector3(pocket_x + 0.017 * cos(ang), 0.015, 0.017 * sin(ang))
			scs_m.rotation = Vector3(0.0, -ang, 0.0)
			scs_m.set_meta("shoe_angle_rad", ang)
			_gate.add_child(scs_m)
			_mech_colliders.append(scs_m)
			_mandrel_shoes.append(scs_m)
			if not physics_only:
				var svis := MeshInstance3D.new()
				svis.name = "MandrelShoeVisual_%d" % si
				var smesh := BoxMesh.new()
				smesh.size = Vector3(0.006, 0.010, 0.010)
				svis.mesh = smesh
				svis.position = scs_m.position
				svis.rotation = scs_m.rotation
				svis.material_override = shoe_mat
				_gate.add_child(svis)
				_mandrel_shoe_visuals.append(svis)

		# Coaxial visual stripper collar (physical push-off is applied by in_mandrel_release without side-clipping the dropping bore)
		if not physics_only:
			var st_vis := MeshInstance3D.new()
			st_vis.name = "MandrelStripperVisual"
			var st_mesh := CylinderMesh.new()
			st_mesh.top_radius = 0.0255
			st_mesh.bottom_radius = 0.0255
			st_mesh.height = 0.004
			st_mesh.radial_segments = 24
			st_vis.mesh = st_mesh
			st_vis.position = Vector3(pocket_x, 0.032, 0.0)
			st_vis.material_override = shoe_mat
			_gate.add_child(st_vis)
			_mandrel_stripper_vis = st_vis
		add_child(_gate)
		return

	# Dual inner lifting tines (pass between 52 mm pit rails; roller scoop uses 14 mm cradle tines
	# staying 5 mm clear inside the +-23 mm rail gap so the 68 mm tire cannot tip sideways in turns)
	var tine_w := 0.014 if mech_id == "compliant_roller_scoop" else 0.008
	for z_tine in [-0.011, 0.011]:
		var fcs := CollisionShape3D.new()
		var fbox := BoxShape3D.new()
		fbox.size = Vector3(0.078, FORK_TINE_THICKNESS_M, tine_w)
		fcs.shape = fbox
		fcs.position = Vector3(pocket_x, 0.5 * FORK_TINE_THICKNESS_M, z_tine)
		_carriage.add_child(fcs)
		_mech_colliders.append(fcs)

	# Rear pocket backstop
	var bcs := CollisionShape3D.new()
	var bbox := BoxShape3D.new()
	bbox.size = Vector3(0.006, 0.036, side_z * 2.0 + 0.006)
	bcs.shape = bbox
	bcs.position = Vector3(backstop_x, 0.020, 0.0)
	_carriage.add_child(bcs)
	_mech_colliders.append(bcs)

	# Side guide walls (pass outside pit rails)
	for side in [-1.0, 1.0]:
		var scs := CollisionShape3D.new()
		var sbox := BoxShape3D.new()
		sbox.size = Vector3(0.084, 0.036, 0.006)
		scs.shape = sbox
		scs.position = Vector3(pocket_x, 0.020, side * side_z)
		_carriage.add_child(scs)
		_mech_colliders.append(scs)

	if not physics_only:
		var fork_asset := "fork_and_gate_54mm" if _cfg.mechanism_id == "fork_and_54mm_gate" else "roller_scoop_intake"
		var fork_vis := _asset_library.instantiate_visual(
			fork_asset,
			Vector3(0.084, 0.036, side_z * 2.0),
			Color.html("#f59e0b"),
			"medium",
			"box",
			0.42,
			0.45
		)
		_register_part(_carriage, "forks", fork_vis, Vector3(pocket_x, 0.002, 0.0), Vector3(0.13, 0.04, 0.0))
	add_child(_carriage)

	# Articulated Front Retention Mechanism (54 mm prismatic gate OR compliant roller bar)
	_gate = AnimatableBody3D.new()
	_gate.name = "FrontRetentionGate"
	_gate.top_level = true
	_gate.sync_to_physics = true
	_gate.collision_layer = ArenaBuilder.LAYER_MECHANISM
	_gate.collision_mask = ArenaBuilder.LAYER_TIRE

	var gcs := CollisionShape3D.new()
	var gbox := BoxShape3D.new()
	gbox.size = Vector3(0.006, 0.036, side_z * 2.0 + 0.006)
	gcs.shape = gbox
	gcs.position = Vector3(gate_x, 0.024, 0.0)
	_gate.add_child(gcs)
	_mech_colliders.append(gcs)

	if not physics_only:
		if _cfg.mechanism_id == "fork_and_54mm_gate":
			var gate_vis := _asset_library.instantiate_visual(
				"gate_54mm_bar",
				Vector3(0.008, 0.036, side_z * 2.0),
				Color.html("#ef4444"),
				"medium",
				"box",
				0.38,
				0.5
			)
			_register_part(_gate, "gate", gate_vis, Vector3(gate_x, 0.006, 0.0), Vector3(0.20, 0.06, 0.0))
		else:
			var scoop_vis := _asset_library.instantiate_visual(
				"roller_scoop_intake",
				Vector3(0.020, 0.026, side_z * 2.0),
				Color.html("#10b981"),
				"medium",
				"cylinder",
				0.65,
				0.1
			)
			_register_part(_gate, "roller_scoop", scoop_vis, Vector3(gate_x, 0.010, 0.0), Vector3(0.18, 0.06, 0.0))

	add_child(_gate)


func _build_helpers() -> void:
	# 1. Onboard Camera Anchor (+4.5 in forward on 10 in chassis, recessed to stay inside compact decks)
	var cam_fwd_m := minf(SensorSuite.CAMERA_FORWARD_IN * IN_TO_M, 0.5 * _cfg.chassis_length_in * IN_TO_M - 0.012)
	_onboard_cam_anchor = Node3D.new()
	_onboard_cam_anchor.name = "OnboardCameraAnchor"
	_onboard_cam_anchor.position = Vector3(
		cam_fwd_m,
		_cfg.sensor_height_in * IN_TO_M,
		0.0
	)
	_onboard_cam_anchor.rotation = Vector3(0.0, -PI * 0.5, 0.0)
	add_child(_onboard_cam_anchor)

	if physics_only:
		return

	# 2. Exact 10 in (0.254 m) Translucent Sizing-Box Cage
	_sizing_box = Node3D.new()
	_sizing_box.name = "SizingBox"
	_sizing_box.position = Vector3(0.0, 0.5 * SIZING_BOX_M, 0.0)
	_sizing_box.visible = _sizing_box_visible
	_sizing_box.set_meta("sizing_box_m", Vector3(SIZING_BOX_M, SIZING_BOX_M, SIZING_BOX_M))

	var box_mi := MeshInstance3D.new()
	box_mi.name = "SizingCubeFill"
	var bmesh := BoxMesh.new()
	bmesh.size = Vector3(SIZING_BOX_M, SIZING_BOX_M, SIZING_BOX_M)
	box_mi.mesh = bmesh
	var bmat := StandardMaterial3D.new()
	bmat.albedo_color = Color(0.22, 0.85, 1.0, 0.14)
	bmat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	bmat.cull_mode = BaseMaterial3D.CULL_DISABLED
	bmat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	bmat.vertex_color_use_as_albedo = false
	box_mi.material_override = bmat
	_sizing_box.add_child(box_mi)

	var edge_mi := MeshInstance3D.new()
	edge_mi.name = "SizingCubeEdges"
	edge_mi.mesh = _build_wireframe_box_mesh(Vector3(SIZING_BOX_M, SIZING_BOX_M, SIZING_BOX_M))
	var emat := StandardMaterial3D.new()
	emat.albedo_color = Color(0.30, 0.92, 1.0, 0.9)
	emat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	emat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	emat.vertex_color_use_as_albedo = false
	edge_mi.material_override = emat
	_sizing_box.add_child(edge_mi)
	add_child(_sizing_box)

	# 3. EKF Pose Ghost (top_level = true, zero colliders)
	_ekf_ghost = Node3D.new()
	_ekf_ghost.name = "EkfGhost"
	_ekf_ghost.top_level = true
	_ekf_ghost.visible = _ekf_visible

	var width_m := _cfg.chassis_width_in * IN_TO_M
	var length_m := _cfg.chassis_length_in * IN_TO_M
	var ghost_mi := MeshInstance3D.new()
	if _cfg.chassis_shape == "round":
		var gcyl := CylinderMesh.new()
		gcyl.top_radius = 0.5 * width_m
		gcyl.bottom_radius = 0.5 * width_m
		gcyl.height = 0.04
		ghost_mi.mesh = gcyl
	else:
		var gbox := BoxMesh.new()
		gbox.size = Vector3(length_m, 0.04, width_m)
		ghost_mi.mesh = gbox
	ghost_mi.position = Vector3(0.0, 0.025, 0.0)
	var gmat := StandardMaterial3D.new()
	gmat.albedo_color = Color(0.18, 0.95, 0.65, 0.32)
	gmat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	gmat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	gmat.vertex_color_use_as_albedo = false
	ghost_mi.material_override = gmat
	_ekf_ghost.add_child(ghost_mi)

	var arrow_mi := MeshInstance3D.new()
	var abox := BoxMesh.new()
	abox.size = Vector3(0.09, 0.012, 0.016)
	arrow_mi.mesh = abox
	arrow_mi.position = Vector3(0.5 * length_m + 0.03, 0.035, 0.0)
	arrow_mi.material_override = gmat
	_ekf_ghost.add_child(arrow_mi)

	add_child(_ekf_ghost)
	_sync_ekf_ghost_transform()


func _build_wireframe_box_mesh(sz: Vector3) -> ImmediateMesh:
	var hx := sz.x * 0.5
	var hy := sz.y * 0.5
	var hz := sz.z * 0.5
	var im := ImmediateMesh.new()
	im.surface_begin(Mesh.PRIMITIVE_LINES)
	var corners := [
		Vector3(-hx, -hy, -hz), Vector3(hx, -hy, -hz),
		Vector3(hx, -hy, hz), Vector3(-hx, -hy, hz),
		Vector3(-hx, hy, -hz), Vector3(hx, hy, -hz),
		Vector3(hx, hy, hz), Vector3(-hx, hy, hz),
	]
	var edges := [
		[0, 1], [1, 2], [2, 3], [3, 0],
		[4, 5], [5, 6], [6, 7], [7, 4],
		[0, 4], [1, 5], [2, 6], [3, 7],
	]
	for e in edges:
		im.surface_add_vertex(corners[e[0]])
		im.surface_add_vertex(corners[e[1]])
	im.surface_end()
	return im


func _register_part(parent: Node, part_name: String, node: Node3D, base_pos: Vector3, explode_offset: Vector3) -> void:
	node.position = base_pos
	parent.add_child(node)
	_part_nodes[part_name] = node
	_part_base_pos[part_name] = base_pos
	_part_explode_offset[part_name] = explode_offset


func _apply_exploded_transforms() -> void:
	for pname in _part_nodes.keys():
		var node: Variant = _part_nodes[pname]
		if node is Node3D and is_instance_valid(node):
			var base_p: Vector3 = _part_base_pos.get(pname, Vector3.ZERO)
			var off_p: Vector3 = _part_explode_offset.get(pname, Vector3.ZERO)
			(node as Node3D).position = base_p + off_p * _exploded_factor


func teleport_mechanisms_reset() -> void:
	_tire_cache_frame = -1
	_mechanism_snap_hold_frames = 1
	_sync_mechanism_transforms(true)


func suppress_kinematic_sweep(frames: int = 1) -> void:
	_mechanism_snap_hold_frames = maxi(_mechanism_snap_hold_frames, maxi(1, frames))
	_sync_mechanism_transforms(true)


func _apply_bare_floor_mechanism_forces(dt: float) -> void:
	if not is_inside_tree() or _cfg == null or not _cfg.has_pickup or dt <= 1e-6:
		return
	var mech_id := _resolve_pickup_mechanism()
	if mech_id != "beveled_wedge_roller_scoop" and mech_id != "bore_mandrel_fork":
		return
	var arena := _resolve_arena_ref()
	if arena == null:
		return
	var tires: Array[RigidBody3D] = []
	var rt := arena.get_red_tire()
	if rt != null and is_instance_valid(rt) and rt.is_inside_tree():
		tires.append(rt)
	var bt := arena.get_blue_tire()
	if bt != null and is_instance_valid(bt) and bt.is_inside_tree():
		tires.append(bt)
	if tires.is_empty():
		return

	var inv_xf := global_transform.affine_inverse()
	var fwd_dir := global_basis.x
	var right_dir := global_basis.z
	var pocket_x := _pocket_x_m()
	var gate_x := pocket_x + 0.046
	var half_intake := 0.5 * (_cfg.intake_width_mm * 0.001)
	var side_z := clampf(half_intake - 0.018, 0.044, 0.052 if (_cfg.chassis_width_in * IN_TO_M) < 0.240 else 0.074)
	var lift_v_y := (_current_lift_m - _prev_lift_m) / maxf(1e-4, dt)

	for tire in tires:
		if tire.global_position.distance_squared_to(global_position) > 0.09:
			continue
		var local_p := inv_xf * tire.global_position
		var m_tire := maxf(0.02, tire.mass)
		var g_n := m_tire * RobotConfig.G_MPS2

		if mech_id == "beveled_wedge_roller_scoop":
			var in_eject_mode := _current_lift_m <= 0.012 and _current_gate_open >= 0.88 and (
				_cmd_v < -0.04 or _cmd_gate_target_open >= 0.95
			)
			var in_intake_mode := (not in_eject_mode) and _current_lift_m <= 0.012 and _cmd_v >= -0.02 and (
				(_current_gate_open >= 0.35 and _current_gate_open <= 0.86 and _cmd_gate_target_open <= 0.86)
				or (_cmd_gate_target_open < _current_gate_open - 0.02)
			)
			if in_intake_mode:
				if local_p.x >= pocket_x - 0.024 and local_p.x <= gate_x + 0.056 and absf(local_p.z) <= side_z - 0.004 and local_p.y >= 0.005 and local_p.y <= 0.058:
					var rel_v := tire.linear_velocity - linear_velocity
					var pull_ramp := clampf((local_p.x - (pocket_x - 0.004)) / 0.020, 0.0, 1.0)
					# Motorized compliant urethane top roller:
					# At the leading wedge toe, roller lift+pull eases the flat tire lip smoothly onto the 10 deg ramp;
					# once past the crest onto the cradle, gentle downward pinch seats the tire flat against the backstop.
					var on_entry_ramp := local_p.x > pocket_x + 0.014
					var climb_need := clampf((0.0255 - local_p.y) / 0.010, 0.0, 1.0)
					var fy_roller := (1.55 * g_n * climb_need) if on_entry_ramp else (-0.35 * g_n * pull_ramp)
					var pull_gain := 3.2 if on_entry_ramp else 2.4
					var f_pull := -fwd_dir * (pull_gain * g_n * pull_ramp)
					var f_vert := Vector3(0.0, fy_roller, 0.0)
					var f_center := -right_dir * clampf(local_p.z * 115.0 * g_n, -1.6 * g_n, 1.6 * g_n)
					var f_damp := Vector3(rel_v.x, 0.0, rel_v.z) * (-4.5 * m_tire)
					var f_tot := f_pull + f_vert + f_center + f_damp
					tire.apply_central_force(f_tot)
					apply_central_force(-f_tot)
					# Compliant top roller damps pitch/roll bounce so hollow tire rides flat up the wedge
					var av := tire.angular_velocity
					var level_axis := tire.global_basis.y.cross(Vector3.UP)
					tire.apply_torque(level_axis * 0.035 + Vector3(-av.x * 0.006, 0.0, -av.z * 0.006))
			elif in_eject_mode:
				if local_p.x >= pocket_x - 0.038 and local_p.x <= gate_x + 0.022 and absf(local_p.z) <= side_z + 0.008 and local_p.y <= 0.050:
					var f_eject := Vector3.ZERO
					if local_p.x <= pocket_x + 0.024:
						f_eject += fwd_dir * (1.20 * g_n)
					if local_p.x > pocket_x + 0.006:
						f_eject += Vector3(0.0, -0.35 * g_n, 0.0)
					if f_eject != Vector3.ZERO:
						tire.apply_central_force(f_eject)
						apply_central_force(-f_eject)
					var av_e := tire.angular_velocity
					var level_axis_e := tire.global_basis.y.cross(Vector3.UP)
					tire.apply_torque(level_axis_e * 0.055 + Vector3(-av_e.x * 0.008, 0.0, -av_e.z * 0.008))
		elif mech_id == "bore_mandrel_fork":
			var err_xz := Vector2(local_p.x - pocket_x, local_p.z)
			var radial_err := err_xz.length()
			var tire_cy_car := local_p.y - (_current_lift_m + CARRIAGE_BASE_Y_M)
			var mandrel_world := global_transform * Vector3(pocket_x, _current_lift_m + CARRIAGE_BASE_Y_M + 0.0168, 0.0)
			var tire_h_floor := tire.global_position.y - _arena_y - 0.5 * ArenaBuilder.TIRE_THICKNESS_M
			var in_mandrel_release := _current_gate_open >= 0.45 and _cmd_gate_target_open >= 0.85 and _current_lift_m <= 0.028 and radial_err <= 0.032 and tire_cy_car >= -0.010 and tire_cy_car <= 0.042
			if in_mandrel_release:
				# Coaxial stripper collar presses tire flat onto the floor so the smooth mandrel pulls cleanly out of the bore
				var strip_down := (-3.2 * g_n) if tire_h_floor > 0.001 else (-0.8 * g_n)
				var f_strip := Vector3(0.0, strip_down, 0.0)
				tire.apply_central_force(f_strip)
				apply_central_force(-f_strip)
				var av_r := tire.angular_velocity
				var level_axis_r := tire.global_basis.y.cross(Vector3.UP)
				tire.apply_torque(level_axis_r * 0.095 + Vector3(-av_r.x * 0.010, 0.0, -av_r.z * 0.010))
			# 1. Tapered lead-in chamfer self-centering during downward insertion (strictly gated inside Ø40.30 mm bore chamfer funnel)
			elif _current_gate_open > 0.35 and (_cmd_lift_target_m < _current_lift_m - 0.001 or _current_lift_m <= 0.008) and radial_err <= 0.024 and radial_err > 1e-4 and tire_cy_car >= -0.024 and tire_cy_car <= 0.036:
				var rel_v_i := tire.linear_velocity - linear_velocity
				var f_lat_local := -err_xz / radial_err * minf(3.8 * g_n, radial_err * 300.0 * g_n)
				var f_lead := fwd_dir * f_lat_local.x + right_dir * f_lat_local.y - Vector3(rel_v_i.x, 0.0, rel_v_i.z) * (5.5 * m_tire)
				tire.apply_central_force(f_lead)
				apply_central_force(-f_lead)
				var av_i := tire.angular_velocity
				var level_axis_i := tire.global_basis.y.cross(Vector3.UP)
				tire.apply_torque(level_axis_i * 0.14 + Vector3(-av_i.x * 0.012, 0.0, -av_i.z * 0.012))
			# 2. Spring-loaded 3-jaw radial bore-catch collet friction (ONLY when shoes deployed & bore concentric on mandrel)
			elif _current_gate_open <= 0.35 and radial_err <= 0.020 and tire_cy_car >= -0.006 and tire_cy_car <= 0.036:
				var engage := clampf(1.0 - (_current_gate_open / 0.35), 0.0, 1.0)
				var max_fric_n := 8.5 * engage  # 3 radial shoes * ~2.4 N clamp * mu=1.2
				var r_arm := mandrel_world - global_position
				var v_mandrel := linear_velocity + angular_velocity.cross(r_arm) + Vector3(0.0, lift_v_y, 0.0)
				var pos_err := mandrel_world - tire.global_position
				var vel_err := v_mandrel - tire.linear_velocity
				var fy := clampf(g_n + m_tire * (20.0 * vel_err.y + 240.0 * pos_err.y), -max_fric_n, max_fric_n)
				var fh := Vector3(
					m_tire * (20.0 * vel_err.x + 280.0 * pos_err.x),
					0.0,
					m_tire * (20.0 * vel_err.z + 280.0 * pos_err.z)
				)
				if fh.length() > max_fric_n:
					fh = fh.normalized() * max_fric_n
				var f_collet := Vector3(fh.x, fy, fh.z)
				tire.apply_central_force(f_collet)
				apply_central_force(-f_collet)
				var level_axis_m := tire.global_basis.y.cross(Vector3.UP)
				tire.apply_torque(level_axis_m * (0.085 * engage) - tire.angular_velocity * (0.009 * engage))


func _sync_mechanism_transforms(snap: bool) -> void:
	if _carriage == null and _gate == null:
		return

	var mech_id := _resolve_pickup_mechanism()
	var gate_travel_m := (_cfg.gate_travel_mm * 0.001) if _cfg != null and _cfg.gate_travel_mm > 0.0 else 0.054
	if _front_nose_gate_col != null and is_instance_valid(_front_nose_gate_col):
		_front_nose_gate_col.position.y = FRONT_SKIRT_CLEARANCE_M + 0.023 + _current_gate_open * gate_travel_m

	var release_blend := clampf((0.003 - _current_lift_m) / 0.003, 0.0, 1.0) * clampf((_current_gate_open - 0.5) / 0.5, 0.0, 1.0)
	var pitch_rad := 0.0
	if mech_id == "beveled_wedge_roller_scoop":
		pitch_rad = -deg_to_rad(4.0) * release_blend
	elif mech_id != "bore_mandrel_fork":
		pitch_rad = -deg_to_rad(14.0) * release_blend
	var tip_x := _pocket_x_m() + 0.039
	var pivot := Vector3(tip_x, _current_lift_m + CARRIAGE_BASE_Y_M, 0.0)
	var fork_local := Transform3D(Basis(Vector3.BACK, pitch_rad), pivot) * Transform3D(Basis.IDENTITY, Vector3(-tip_x, 0.0, 0.0))
	var gate_local := fork_local if mech_id == "bore_mandrel_fork" else Transform3D(Basis.IDENTITY, Vector3(0.0, _current_lift_m + _current_gate_open * gate_travel_m, 0.0))

	if mech_id == "bore_mandrel_fork" and not _mandrel_shoes.is_empty():
		var px_m := _pocket_x_m()
		# Deployed (gate_open=0.0): shoe center r=17.0 mm (outer r=20.0 mm, kissing Ø40.30 mm bore);
		# Retracted (gate_open=1.0): shoe center r=7.0 mm (outer r=10.0 mm, strictly inside Ø34 mm pin).
		var shoe_r := lerpf(0.0170, 0.0070, clampf(_current_gate_open, 0.0, 1.0))
		for si in range(_mandrel_shoes.size()):
			var scs_m := _mandrel_shoes[si]
			if scs_m != null and is_instance_valid(scs_m):
				var ang := float(scs_m.get_meta("shoe_angle_rad", float(si) * (TAU / 3.0)))
				var spos := Vector3(px_m + shoe_r * cos(ang), 0.015, shoe_r * sin(ang))
				scs_m.position = spos
				if si < _mandrel_shoe_visuals.size():
					var svis := _mandrel_shoe_visuals[si]
					if svis != null and is_instance_valid(svis):
						svis.position = spos
		if _mandrel_stripper_vis != null and is_instance_valid(_mandrel_stripper_vis):
			var in_strip_release := _cmd_gate_target_open >= 0.85 and _current_lift_m <= 0.016 and (
				_cmd_lift_target_m >= _current_lift_m - 0.0005 or _current_lift_m <= 0.0012
			)
			var strip_t := clampf((_current_gate_open - 0.45) / 0.55, 0.0, 1.0) if in_strip_release else 0.0
			var strip_down_y := maxf(0.0105, 0.0265 - _current_lift_m)
			var strip_y := lerpf(0.032, strip_down_y, strip_t)
			_mandrel_stripper_vis.position = Vector3(px_m, strip_y, 0.0)

	var base_xf := global_transform if is_inside_tree() else transform
	var c_xf := base_xf * fork_local
	var g_xf := base_xf * gate_local

	var hold_direct := snap
	if snap:
		_mechanism_snap_hold_frames = maxi(_mechanism_snap_hold_frames, 1)
	elif _mechanism_snap_hold_frames > 0:
		_mechanism_snap_hold_frames -= 1
		hold_direct = true

	_apply_animatable_body_transform(_carriage, c_xf, hold_direct)
	_apply_animatable_body_transform(_gate, g_xf, hold_direct)


func _apply_animatable_body_transform(body: AnimatableBody3D, xf: Transform3D, hold_direct: bool) -> void:
	if body == null or not is_instance_valid(body):
		return
	var in_tree := is_inside_tree() and body.is_inside_tree()
	if hold_direct:
		if body.sync_to_physics:
			body.sync_to_physics = false
		if in_tree:
			var rid := body.get_rid()
			PhysicsServer3D.body_set_mode(rid, PhysicsServer3D.BODY_MODE_STATIC)
			body.global_transform = xf
			PhysicsServer3D.body_set_state(rid, PhysicsServer3D.BODY_STATE_TRANSFORM, xf)
			PhysicsServer3D.body_set_state(rid, PhysicsServer3D.BODY_STATE_LINEAR_VELOCITY, Vector3.ZERO)
			PhysicsServer3D.body_set_state(rid, PhysicsServer3D.BODY_STATE_ANGULAR_VELOCITY, Vector3.ZERO)
			PhysicsServer3D.body_set_mode(rid, PhysicsServer3D.BODY_MODE_KINEMATIC)
		else:
			body.transform = xf
	else:
		if not body.sync_to_physics:
			body.sync_to_physics = true
		if in_tree:
			body.global_transform = xf
		else:
			body.transform = xf


func _sync_ekf_ghost_transform() -> void:
	if _ekf_ghost == null or not is_instance_valid(_ekf_ghost):
		return
	var wpos := ArenaBuilder.arena_in_to_world(_ekf_pose_in.x, _ekf_pose_in.y, 0.0, _arena_y)
	var xf := Transform3D(Basis(Vector3.UP, _ekf_pose_in.z), wpos)
	if is_inside_tree() and _ekf_ghost.is_inside_tree():
		_ekf_ghost.global_transform = xf
	else:
		_ekf_ghost.transform = xf
