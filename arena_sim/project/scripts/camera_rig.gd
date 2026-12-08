class_name CameraRig
extends Node3D

signal mode_changed(mode: String)
signal walk_perspective_changed(perspective: String)

const VALID_MODES: Array[String] = ["orbit", "chase", "onboard", "walk"]
const VALID_ORBIT_VIEWPOINTS: Array[String] = ["overview", "pit_exchange", "east_hairpin", "start_box"]

const ORBIT_DEFAULT_TARGET := Vector3(0.0, ArenaBuilder.ARENA_SURFACE_Y + 0.02, 0.0)
const ORBIT_DEFAULT_YAW := 0.16
const ORBIT_DEFAULT_PITCH := -0.795 # ~ -45.5 deg
const ORBIT_DEFAULT_DISTANCE := 2.42
const ORBIT_MIN_DISTANCE := 0.55
const ORBIT_MAX_DISTANCE := 6.20
const ORBIT_MIN_PITCH := -1.466 # ~ -84 deg
const ORBIT_MAX_PITCH := -0.140 # ~ -8 deg
const ORBIT_SENSITIVITY := 0.0065
const ORBIT_SMOOTH_RATE := 18.0

const CHASE_HEIGHT_OFFSET := 0.16
const CHASE_DEFAULT_DISTANCE := 0.78
const CHASE_MIN_DISTANCE := 0.35
const CHASE_MAX_DISTANCE := 1.85
const CHASE_DEFAULT_PITCH := -0.384 # ~ -22 deg
const CHASE_SMOOTH_POS := 14.0
const CHASE_SMOOTH_YAW := 12.0

const ONBOARD_FOV_DEG := 90.0

const WALK_START_POS := Vector3(0.0, 0.0, 1.65)
const WALK_SPEED_M_S := 2.2
const WALK_SPRINT_M_S := 4.0
const WALK_STAND_EYE_Y := 1.62
const WALK_CROUCH_EYE_Y := 0.93
const WALK_CROUCH_SPEED_M_S := 3.6
const WALK_3P_DISTANCE := 1.55
const WALK_MIN_PITCH := -1.396 # ~ -80 deg
const WALK_MAX_PITCH := 1.396  # ~ +80 deg
const WALK_LOOK_SENSITIVITY := 0.0045
const WALK_DEFAULT_PITCH := -0.26

var _mode: String = "orbit"
var _walk_third_person: bool = false
var _is_crouching: bool = false

var _orbit_pivot: Node3D = null
var _orbit_cam: Camera3D = null
var _orbit_target_goal: Vector3 = ORBIT_DEFAULT_TARGET
var _orbit_target_cur: Vector3 = ORBIT_DEFAULT_TARGET
var _orbit_yaw_goal: float = ORBIT_DEFAULT_YAW
var _orbit_yaw_cur: float = ORBIT_DEFAULT_YAW
var _orbit_pitch_goal: float = ORBIT_DEFAULT_PITCH
var _orbit_pitch_cur: float = ORBIT_DEFAULT_PITCH
var _orbit_dist_goal: float = ORBIT_DEFAULT_DISTANCE
var _orbit_dist_cur: float = ORBIT_DEFAULT_DISTANCE
var _active_orbit_viewpoint: String = "overview"

var _chase_pivot: Node3D = null
var _chase_spring: SpringArm3D = null
var _chase_cam: Camera3D = null
var _chase_yaw_cur: float = -PI * 0.5
var _chase_yaw_offset: float = 0.0
var _chase_pitch_rad: float = CHASE_DEFAULT_PITCH
var _chase_dist: float = CHASE_DEFAULT_DISTANCE
var _chase_needs_snap: bool = true
var _excluded_robot_id: int = 0

var _onboard_cam: Camera3D = null

var _walk_body: CharacterBody3D = null
var _walk_head: Node3D = null
var _walk_cam_1p: Camera3D = null
var _walk_spring: SpringArm3D = null
var _walk_cam_3p: Camera3D = null
var _walk_avatar: MeshInstance3D = null
var _walk_yaw: float = 0.0
var _walk_pitch: float = WALK_DEFAULT_PITCH
var _walk_eye_y: float = WALK_STAND_EYE_Y

var _last_robot: RobotRig3D = null


func _init() -> void:
	name = "CameraRig"
	_build_cameras()
	_activate_current_camera()


func _enter_tree() -> void:
	if _walk_spring != null and _walk_body != null:
		_walk_spring.add_excluded_object(_walk_body.get_rid())
	_activate_current_camera()


func set_mode(mode: String) -> void:
	var clean := mode.strip_edges().to_lower()
	if not (clean in VALID_MODES):
		return
	var changed := (_mode != clean)
	_mode = clean
	if _mode == "chase":
		_chase_needs_snap = true
	_activate_current_camera()
	if _last_robot != null and is_instance_valid(_last_robot):
		step_camera(0.0, _last_robot, {})
	if changed:
		mode_changed.emit(_mode)


func get_mode() -> String:
	return _mode


func toggle_walk_perspective() -> String:
	_walk_third_person = not _walk_third_person
	_activate_current_camera()
	var persp := get_walk_perspective()
	walk_perspective_changed.emit(persp)
	return persp


func get_walk_perspective() -> String:
	return "third_person" if _walk_third_person else "first_person"


func is_walk_third_person() -> bool:
	return _walk_third_person


func is_crouching() -> bool:
	return _is_crouching


func get_active_camera() -> Camera3D:
	match _mode:
		"chase":
			return _chase_cam
		"onboard":
			return _onboard_cam
		"walk":
			return _walk_cam_3p if _walk_third_person else _walk_cam_1p
		_:
			return _orbit_cam


func get_chase_spring_arm() -> SpringArm3D:
	return _chase_spring


func get_walk_spring_arm() -> SpringArm3D:
	return _walk_spring


func get_walk_body() -> CharacterBody3D:
	return _walk_body


func reset_orbit() -> void:
	_orbit_target_goal = ORBIT_DEFAULT_TARGET
	_orbit_target_cur = ORBIT_DEFAULT_TARGET
	_orbit_yaw_goal = ORBIT_DEFAULT_YAW
	_orbit_yaw_cur = ORBIT_DEFAULT_YAW
	_orbit_pitch_goal = ORBIT_DEFAULT_PITCH
	_orbit_pitch_cur = ORBIT_DEFAULT_PITCH
	_orbit_dist_goal = ORBIT_DEFAULT_DISTANCE
	_orbit_dist_cur = ORBIT_DEFAULT_DISTANCE
	_active_orbit_viewpoint = "overview"
	_apply_orbit_transforms()


func set_orbit_viewpoint(preset_id: String, snap: bool = false) -> bool:
	var key := preset_id.strip_edges().to_lower()
	if not (key in VALID_ORBIT_VIEWPOINTS):
		return false
	var target := ORBIT_DEFAULT_TARGET
	var yaw := ORBIT_DEFAULT_YAW
	var pitch := ORBIT_DEFAULT_PITCH
	var dist := ORBIT_DEFAULT_DISTANCE
	match key:
		"pit_exchange":
			target = ArenaBuilder.arena_in_to_world(10.0, 24.0, 2.0, ArenaBuilder.ARENA_SURFACE_Y)
			yaw = 0.62
			pitch = -0.62
			dist = 1.15
		"east_hairpin":
			target = ArenaBuilder.arena_in_to_world(76.0, 24.0, 2.0, ArenaBuilder.ARENA_SURFACE_Y)
			yaw = -0.58
			pitch = -0.58
			dist = 1.32
		"start_box":
			target = ArenaBuilder.arena_in_to_world(23.5, 38.5, 2.5, ArenaBuilder.ARENA_SURFACE_Y)
			yaw = -0.32
			pitch = -0.46
			dist = 0.98
		_:
			pass
	if _mode != "orbit":
		set_mode("orbit")
	_active_orbit_viewpoint = key
	_orbit_target_goal = target
	_orbit_yaw_goal = yaw
	_orbit_pitch_goal = clampf(pitch, ORBIT_MIN_PITCH, ORBIT_MAX_PITCH)
	_orbit_dist_goal = clampf(dist, ORBIT_MIN_DISTANCE, ORBIT_MAX_DISTANCE)
	if snap:
		_orbit_target_cur = _orbit_target_goal
		_orbit_yaw_cur = _orbit_yaw_goal
		_orbit_pitch_cur = _orbit_pitch_goal
		_orbit_dist_cur = _orbit_dist_goal
		_apply_orbit_transforms()
	return true


func get_orbit_viewpoint() -> String:
	return _active_orbit_viewpoint


func get_orbit_target_goal() -> Vector3:
	return _orbit_target_goal


func get_orbit_target_current() -> Vector3:
	return _orbit_target_cur


func focus_arena_point(arena_pt_in: Vector2, snap: bool = false) -> Dictionary:
	if not is_finite(arena_pt_in.x) or not is_finite(arena_pt_in.y):
		return {"ok": false, "error": "Non-finite arena point"}
	var clamped := Vector2(clampf(arena_pt_in.x, 0.0, 96.0), clampf(arena_pt_in.y, 0.0, 48.0))
	var target := ArenaBuilder.arena_in_to_world(clamped.x, clamped.y, 2.0, ArenaBuilder.ARENA_SURFACE_Y)
	if _mode != "orbit":
		set_mode("orbit")
	_active_orbit_viewpoint = "custom_focus"
	_orbit_target_goal = target
	if snap:
		_orbit_target_cur = target
		_apply_orbit_transforms()
	return {
		"ok": true,
		"mode": _mode,
		"arena_pt_in": [snappedf(clamped.x, 0.01), snappedf(clamped.y, 0.01)],
		"target_world": [snappedf(target.x, 0.0001), snappedf(target.y, 0.0001), snappedf(target.z, 0.0001)],
	}


func reset_walk() -> void:
	if _walk_body != null:
		_walk_body.position = WALK_START_POS
		_walk_body.velocity = Vector3.ZERO
	_walk_yaw = 0.0
	_walk_pitch = WALK_DEFAULT_PITCH
	_walk_eye_y = WALK_STAND_EYE_Y
	_is_crouching = false
	_apply_walk_transforms()


func reset_chase() -> void:
	_chase_yaw_offset = 0.0
	_chase_pitch_rad = CHASE_DEFAULT_PITCH
	_chase_dist = CHASE_DEFAULT_DISTANCE
	_chase_needs_snap = true
	if _chase_spring != null:
		_chase_spring.spring_length = _chase_dist
	if _last_robot != null and is_instance_valid(_last_robot):
		_step_chase(0.0, _last_robot)


func reset_active_camera() -> String:
	match _mode:
		"chase":
			reset_chase()
		"walk":
			reset_walk()
		"orbit":
			reset_orbit()
	return _mode


func orbit_drag(delta_px: Vector2) -> void:
	if not is_finite(delta_px.x) or not is_finite(delta_px.y):
		return
	if _mode == "walk":
		_apply_walk_look(delta_px * (WALK_LOOK_SENSITIVITY / ORBIT_SENSITIVITY))
		return
	if _mode == "chase":
		_chase_yaw_offset = SensorSuite.wrap_angle(_chase_yaw_offset - delta_px.x * ORBIT_SENSITIVITY)
		_chase_pitch_rad = clampf(_chase_pitch_rad - delta_px.y * ORBIT_SENSITIVITY, ORBIT_MIN_PITCH, ORBIT_MAX_PITCH)
		return
	_orbit_yaw_goal = wrapf(_orbit_yaw_goal - delta_px.x * ORBIT_SENSITIVITY, -PI, PI)
	_orbit_pitch_goal = clampf(_orbit_pitch_goal - delta_px.y * ORBIT_SENSITIVITY, ORBIT_MIN_PITCH, ORBIT_MAX_PITCH)


func orbit_pan(delta_px: Vector2) -> void:
	if not is_finite(delta_px.x) or not is_finite(delta_px.y):
		return
	if _mode != "orbit" or _orbit_pivot == null:
		return
	var right := _orbit_pivot.basis.x
	var fwd := Vector3(_orbit_pivot.basis.z.x, 0.0, _orbit_pivot.basis.z.z)
	if fwd.length_squared() < 1e-6:
		fwd = Vector3.BACK
	else:
		fwd = fwd.normalized()
	var pan_scale := _orbit_dist_goal * 0.0014
	var next_target := _orbit_target_goal - right * (delta_px.x * pan_scale) - fwd * (delta_px.y * pan_scale)
	next_target.x = clampf(next_target.x, -3.5, 3.5)
	next_target.y = clampf(next_target.y, 0.25, 2.2)
	next_target.z = clampf(next_target.z, -2.8, 2.8)
	_orbit_target_goal = next_target


func orbit_zoom(delta: float) -> void:
	if not is_finite(delta):
		return
	if _mode == "chase":
		_chase_dist = clampf(_chase_dist + delta, CHASE_MIN_DISTANCE, CHASE_MAX_DISTANCE)
		if _chase_spring != null:
			_chase_spring.spring_length = _chase_dist
		return
	_orbit_dist_goal = clampf(_orbit_dist_goal + delta, ORBIT_MIN_DISTANCE, ORBIT_MAX_DISTANCE)


func step_camera(dt: float, robot: RobotRig3D, input_state: Dictionary = {}) -> void:
	_last_robot = robot
	var step_dt := clampf(dt, 0.0, 0.1) if (is_finite(dt) and dt > 0.0) else 0.0

	if bool(input_state.get("toggle_perspective", false)):
		toggle_walk_perspective()

	if input_state.has("orbit_drag") and input_state["orbit_drag"] is Vector2:
		orbit_drag(input_state["orbit_drag"] as Vector2)
	if input_state.has("orbit_pan") and input_state["orbit_pan"] is Vector2:
		orbit_pan(input_state["orbit_pan"] as Vector2)
	if input_state.has("orbit_zoom") and _is_finite_num(input_state["orbit_zoom"]):
		orbit_zoom(float(input_state["orbit_zoom"]))
	if input_state.has("walk_look") and input_state["walk_look"] is Vector2:
		_apply_walk_look(input_state["walk_look"] as Vector2)

	match _mode:
		"orbit":
			_step_orbit(step_dt)
		"chase":
			_step_chase(step_dt, robot)
		"onboard":
			_step_onboard(robot)
		"walk":
			_step_walk(step_dt, input_state)


func _build_cameras() -> void:
	# 1. Orbit mode
	_orbit_pivot = Node3D.new()
	_orbit_pivot.name = "OrbitPivot"
	add_child(_orbit_pivot)

	_orbit_cam = Camera3D.new()
	_orbit_cam.name = "OrbitCamera"
	_orbit_cam.fov = 52.0
	_orbit_cam.near = 0.04
	_orbit_cam.far = 50.0
	_orbit_pivot.add_child(_orbit_cam)
	_apply_orbit_transforms()

	# 2. Chase mode (SpringArm3D collision pull-in)
	_chase_pivot = Node3D.new()
	_chase_pivot.name = "ChasePivot"
	_chase_pivot.position = Vector3(0.0, ArenaBuilder.ARENA_SURFACE_Y + CHASE_HEIGHT_OFFSET, 0.0)
	_chase_pivot.rotation = Vector3(0.0, _chase_yaw_cur, 0.0)
	add_child(_chase_pivot)

	_chase_spring = SpringArm3D.new()
	_chase_spring.name = "ChaseSpringArm"
	_chase_spring.spring_length = CHASE_DEFAULT_DISTANCE
	_chase_spring.margin = 0.08
	_chase_spring.collision_mask = ArenaBuilder.LAYER_WORLD | ArenaBuilder.LAYER_BARRIER
	_chase_spring.rotation = Vector3(CHASE_DEFAULT_PITCH, 0.0, 0.0)
	_chase_pivot.add_child(_chase_spring)

	_chase_cam = Camera3D.new()
	_chase_cam.name = "ChaseCamera"
	_chase_cam.fov = 58.0
	_chase_cam.near = 0.03
	_chase_cam.far = 50.0
	_chase_cam.position = Vector3(0.0, 0.0, CHASE_DEFAULT_DISTANCE)
	_chase_spring.add_child(_chase_cam)

	# 3. Robot Onboard Camera (+4.5 in anchor, 90 deg FOV = +/-45 deg half-cone)
	_onboard_cam = Camera3D.new()
	_onboard_cam.name = "OnboardCamera"
	_onboard_cam.fov = ONBOARD_FOV_DEG
	_onboard_cam.keep_aspect = Camera3D.KEEP_WIDTH
	_onboard_cam.near = 0.02
	_onboard_cam.far = 40.0
	add_child(_onboard_cam)

	# 4. Walkable Workshop Inspector (CharacterBody3D on floor y = 0.0 + 1st/3rd SpringArm3D)
	_walk_body = CharacterBody3D.new()
	_walk_body.name = "WalkInspectorBody"
	_walk_body.position = WALK_START_POS
	_walk_body.collision_layer = 0
	_walk_body.collision_mask = ArenaBuilder.LAYER_WORLD | ArenaBuilder.LAYER_BARRIER
	add_child(_walk_body)

	var walk_cs := CollisionShape3D.new()
	walk_cs.name = "InspectorCollider"
	var cap := CapsuleShape3D.new()
	cap.radius = 0.24
	cap.height = 1.65
	walk_cs.shape = cap
	walk_cs.position = Vector3(0.0, 0.825, 0.0)
	_walk_body.add_child(walk_cs)

	_walk_avatar = MeshInstance3D.new()
	_walk_avatar.name = "InspectorAvatarMesh"
	var av_mesh := CapsuleMesh.new()
	av_mesh.radius = 0.20
	av_mesh.height = 1.55
	_walk_avatar.mesh = av_mesh
	_walk_avatar.position = Vector3(0.0, 0.82, 0.0)
	var av_mat := StandardMaterial3D.new()
	av_mat.albedo_color = Color.html("#3b82f6")
	av_mat.roughness = 0.65
	av_mat.metallic = 0.05
	av_mat.vertex_color_use_as_albedo = false
	_walk_avatar.material_override = av_mat
	_walk_avatar.visible = false
	_walk_body.add_child(_walk_avatar)

	_walk_head = Node3D.new()
	_walk_head.name = "InspectorHeadPivot"
	_walk_head.position = Vector3(0.0, _walk_eye_y, 0.0)
	_walk_body.add_child(_walk_head)

	_walk_cam_1p = Camera3D.new()
	_walk_cam_1p.name = "WalkFirstPersonCamera"
	_walk_cam_1p.fov = 72.0
	_walk_cam_1p.near = 0.03
	_walk_cam_1p.far = 50.0
	_walk_head.add_child(_walk_cam_1p)

	_walk_spring = SpringArm3D.new()
	_walk_spring.name = "WalkThirdPersonSpringArm"
	_walk_spring.spring_length = WALK_3P_DISTANCE
	_walk_spring.margin = 0.12
	_walk_spring.collision_mask = ArenaBuilder.LAYER_WORLD | ArenaBuilder.LAYER_BARRIER
	_walk_head.add_child(_walk_spring)

	_walk_cam_3p = Camera3D.new()
	_walk_cam_3p.name = "WalkThirdPersonCamera"
	_walk_cam_3p.fov = 68.0
	_walk_cam_3p.near = 0.03
	_walk_cam_3p.far = 50.0
	_walk_cam_3p.position = Vector3(0.0, 0.0, WALK_3P_DISTANCE)
	_walk_spring.add_child(_walk_cam_3p)

	_apply_walk_transforms()


func _activate_current_camera() -> void:
	var active := get_active_camera()
	var all_cams: Array[Camera3D] = [_orbit_cam, _chase_cam, _onboard_cam, _walk_cam_1p, _walk_cam_3p]
	for cam in all_cams:
		if cam != null and is_instance_valid(cam):
			cam.current = (cam == active)
	if _walk_avatar != null and is_instance_valid(_walk_avatar):
		_walk_avatar.visible = (_mode == "walk" and _walk_third_person)


func _step_orbit(dt: float) -> void:
	if dt <= 0.0:
		_orbit_target_cur = _orbit_target_goal
		_orbit_yaw_cur = _orbit_yaw_goal
		_orbit_pitch_cur = _orbit_pitch_goal
		_orbit_dist_cur = _orbit_dist_goal
	else:
		var alpha := 1.0 - exp(-ORBIT_SMOOTH_RATE * dt)
		_orbit_target_cur = _orbit_target_cur.lerp(_orbit_target_goal, alpha)
		_orbit_yaw_cur = lerp_angle(_orbit_yaw_cur, _orbit_yaw_goal, alpha)
		_orbit_pitch_cur = lerpf(_orbit_pitch_cur, _orbit_pitch_goal, alpha)
		_orbit_dist_cur = lerpf(_orbit_dist_cur, _orbit_dist_goal, alpha)
	_apply_orbit_transforms()


func _apply_orbit_transforms() -> void:
	if _orbit_pivot == null or _orbit_cam == null:
		return
	_orbit_pivot.position = _orbit_target_cur
	_orbit_pivot.rotation = Vector3(_orbit_pitch_cur, _orbit_yaw_cur, 0.0)
	_orbit_cam.position = Vector3(0.0, 0.0, _orbit_dist_cur)


func _step_chase(dt: float, robot: RobotRig3D) -> void:
	if _chase_pivot == null or _chase_spring == null:
		return
	var target_pos := Vector3(0.0, ArenaBuilder.ARENA_SURFACE_Y + CHASE_HEIGHT_OFFSET, 0.0)
	var target_yaw := _chase_yaw_cur
	if robot != null and is_instance_valid(robot):
		if robot.is_inside_tree() and _chase_spring.is_inside_tree():
			var rid_id := robot.get_instance_id()
			if _excluded_robot_id != rid_id:
				_chase_spring.clear_excluded_objects()
				_chase_spring.add_excluded_object(robot.get_rid())
				_excluded_robot_id = rid_id
		var r_pos := robot.global_position if robot.is_inside_tree() else robot.position
		var r_basis := robot.global_basis if robot.is_inside_tree() else robot.transform.basis
		var fwd := Vector3(r_basis.x.x, 0.0, r_basis.x.z)
		if fwd.length_squared() < 1e-6:
			fwd = Vector3.RIGHT
		else:
			fwd = fwd.normalized()
		target_pos = r_pos + Vector3(0.0, CHASE_HEIGHT_OFFSET, 0.0)
		target_yaw = atan2(-fwd.x, -fwd.z) + _chase_yaw_offset

	if _chase_needs_snap or dt <= 0.0:
		_chase_pivot.position = target_pos
		_chase_yaw_cur = target_yaw
		_chase_needs_snap = false
	else:
		var a_pos := 1.0 - exp(-CHASE_SMOOTH_POS * dt)
		var a_yaw := 1.0 - exp(-CHASE_SMOOTH_YAW * dt)
		_chase_pivot.position = _chase_pivot.position.lerp(target_pos, a_pos)
		_chase_yaw_cur = lerp_angle(_chase_yaw_cur, target_yaw, a_yaw)

	_chase_pivot.rotation = Vector3(0.0, _chase_yaw_cur, 0.0)
	_chase_spring.rotation = Vector3(_chase_pitch_rad, 0.0, 0.0)
	_chase_spring.spring_length = _chase_dist


func _step_onboard(robot: RobotRig3D) -> void:
	if _onboard_cam == null or robot == null or not is_instance_valid(robot):
		return
	var anchor := robot.get_onboard_camera_anchor()
	if anchor == null or not is_instance_valid(anchor):
		return
	if anchor.is_inside_tree() and _onboard_cam.is_inside_tree():
		_onboard_cam.global_transform = anchor.global_transform
	else:
		var r_xf := robot.global_transform if robot.is_inside_tree() else robot.transform
		_onboard_cam.transform = r_xf * anchor.transform


func _step_walk(dt: float, input_state: Dictionary) -> void:
	if _walk_body == null:
		return

	var move_vec := Vector2.ZERO
	if input_state.has("walk_forward") or input_state.has("walk_strafe"):
		var f := float(input_state.get("walk_forward", 0.0))
		var s := float(input_state.get("walk_strafe", 0.0))
		move_vec = Vector2(s if is_finite(s) else 0.0, -f if is_finite(f) else 0.0)
	elif input_state.has("walk_move") and input_state["walk_move"] is Vector2:
		var v := input_state["walk_move"] as Vector2
		if is_finite(v.x) and is_finite(v.y):
			move_vec = v
	elif InputMap.has_action("move_left") and InputMap.has_action("move_right") and InputMap.has_action("move_forward") and InputMap.has_action("move_back"):
		move_vec = Input.get_vector("move_left", "move_right", "move_forward", "move_back")

	if move_vec.length() > 1.0:
		move_vec = move_vec.normalized()

	var sprint := false
	if input_state.has("sprint"):
		sprint = bool(input_state["sprint"])
	elif InputMap.has_action("sprint"):
		sprint = Input.is_action_pressed("sprint")

	var crouch := false
	if input_state.has("crouch"):
		crouch = bool(input_state["crouch"])
	elif InputMap.has_action("crouch"):
		crouch = Input.is_action_pressed("crouch")
	_is_crouching = crouch

	_apply_walk_transforms()

	var speed := WALK_SPRINT_M_S if sprint else WALK_SPEED_M_S
	var local_dir := Vector3(move_vec.x, 0.0, move_vec.y)
	var world_dir := _walk_body.basis * local_dir
	world_dir.y = 0.0

	if dt > 0.0 and world_dir.length_squared() > 1e-8:
		var rem := world_dir * (speed * dt)
		if _walk_body.is_inside_tree():
			for _slide in range(3):
				if rem.length_squared() < 1e-10:
					break
				var col := _walk_body.move_and_collide(rem)
				if col == null:
					break
				var n := col.get_normal()
				var n_xz := Vector3(n.x, 0.0, n.z)
				if n_xz.length_squared() > 1e-6:
					n_xz = n_xz.normalized()
					rem = col.get_remainder().slide(n_xz)
					rem.y = 0.0
				else:
					rem = Vector3.ZERO
		else:
			_walk_body.position += rem

	_walk_body.position.x = clampf(_walk_body.position.x, -4.55, 4.55)
	_walk_body.position.y = 0.0
	_walk_body.position.z = clampf(_walk_body.position.z, -3.35, 3.35)

	var target_eye_y := WALK_CROUCH_EYE_Y if crouch else WALK_STAND_EYE_Y
	if dt <= 0.0:
		_walk_eye_y = target_eye_y
	else:
		_walk_eye_y = move_toward(_walk_eye_y, target_eye_y, WALK_CROUCH_SPEED_M_S * dt)
	_apply_walk_transforms()


func _apply_walk_look(delta_rad_or_px: Vector2) -> void:
	if not is_finite(delta_rad_or_px.x) or not is_finite(delta_rad_or_px.y):
		return
	_walk_yaw = wrapf(_walk_yaw - delta_rad_or_px.x * WALK_LOOK_SENSITIVITY, -PI, PI)
	_walk_pitch = clampf(_walk_pitch - delta_rad_or_px.y * WALK_LOOK_SENSITIVITY, WALK_MIN_PITCH, WALK_MAX_PITCH)
	_apply_walk_transforms()


func _apply_walk_transforms() -> void:
	if _walk_body != null:
		_walk_body.rotation = Vector3(0.0, _walk_yaw, 0.0)
	if _walk_head != null:
		_walk_head.position = Vector3(0.0, _walk_eye_y, 0.0)
		_walk_head.rotation = Vector3(_walk_pitch, 0.0, 0.0)


static func _is_finite_num(val: Variant) -> bool:
	var t := typeof(val)
	if t != TYPE_FLOAT and t != TYPE_INT:
		return false
	return is_finite(float(val))
