class_name SensorOverlay3D
extends Node3D

const LAYER_KEYS: Array[String] = [
	"tof_rays",
	"camera_cone",
	"planned_path",
	"driven_trail",
	"reference_ghost",
	"sensed_map",
	"contact_heatmap",
	"clearance_gaps",
	"colliders",
]

const COLOR_TOF_WALL := Color(0.18, 0.90, 0.44, 0.62)
const COLOR_TOF_VEHICLE := Color(1.0, 0.38, 0.16, 0.92)
const COLOR_TOF_DROPOUT := Color(0.58, 0.62, 0.68, 0.55)
const COLOR_CAM_FRUSTUM := Color(0.24, 0.84, 1.0, 0.34)
const COLOR_CAM_TAG_LOCK := Color(0.32, 1.0, 0.45, 0.98)
const COLOR_CAM_FLAG_UP := Color(0.98, 0.88, 0.20, 0.98)
const COLOR_CAM_FLAG_DOWN := Color(0.95, 0.58, 0.22, 0.85)
const COLOR_PATH_LINE := Color(0.24, 0.72, 1.0, 0.95)
const COLOR_PATH_STRAIGHT := Color(0.18, 0.80, 1.0, 0.94)
const COLOR_PATH_CURVE := Color(0.98, 0.76, 0.14, 0.96)
const COLOR_PATH_HAIRPIN := Color(1.0, 0.36, 0.22, 0.98)
const PATH_CHEVRON_SPACING_IN := 10.0
const PATH_CHEVRON_BACK_IN := 1.35
const PATH_CHEVRON_HALF_W_IN := 0.85
const COLOR_DRIVEN_TRAIL := Color(0.20, 0.96, 0.70, 0.92)
const COLOR_EKF_TRAIL := Color(0.68, 0.48, 1.0, 0.88)
const COLOR_REF_GHOST_TRAIL := Color(1.0, 0.74, 0.16, 0.94)
const COLOR_REF_GHOST_MARKER := Color(1.0, 0.88, 0.34, 0.98)
const REF_GHOST_DASH_LEN_IN := 1.45
const REF_GHOST_GAP_LEN_IN := 0.55
const EKF_DASH_LEN_IN := 0.85
const EKF_GAP_LEN_IN := 0.45
const COLOR_SENSED_MAP := Color(0.86, 0.34, 1.0, 0.94)
const COLOR_CONTACT_WALL := Color(1.0, 0.74, 0.16, 0.98)
const COLOR_CONTACT_VEHICLE := Color(1.0, 0.28, 0.28, 0.98)
const COLOR_LOOKAHEAD := Color(1.0, 0.90, 0.22, 1.0)
const COLOR_CLEARANCE_WARN := Color(1.0, 0.26, 0.22, 0.98)
const COLOR_PROX_SAFE := Color(0.14, 0.88, 0.56, 0.85)
const COLOR_PROX_CAUTION := Color(0.98, 0.72, 0.14, 0.94)
const COLOR_PROX_DANGER := Color(1.0, 0.24, 0.24, 0.98)
const PROX_BRACKET_MAX_IN := 6.0
const COLOR_COLLIDER_ROBOT := Color(0.20, 1.0, 0.62, 0.90)
const COLOR_COLLIDER_ARENA := Color(0.96, 0.45, 0.88, 0.82)
const COLOR_COLLIDER_ROOM := Color(0.42, 0.52, 0.65, 0.45)

const MAX_TRAIL_POINTS: int = 600
const MAX_CONTACT_PINS: int = 64
const MAX_CONTACT_PULSES: int = 16
const PULSE_DURATION_S: float = 0.85
const HEATMAP_CELL_IN: float = 4.0

var _flags: Dictionary = {
	"tof_rays": true,
	"camera_cone": true,
	"planned_path": true,
	"driven_trail": true,
	"reference_ghost": false,
	"sensed_map": true,
	"contact_heatmap": false,
	"clearance_gaps": true,
	"colliders": false,
}

var _line_mat: StandardMaterial3D = null
var _layers: Dictionary = {}
var _meshes: Dictionary = {}
var _collider_roots: Array[Node] = []
var _layout_ref: ArenaLayoutModel = null
var _trail_points: PackedVector2Array = PackedVector2Array()
var _ekf_trail_points: PackedVector2Array = PackedVector2Array()
var _ref_ghost_points: PackedVector2Array = PackedVector2Array()
var _ref_ghost_pose_in: Vector3 = Vector3.ZERO
var _ref_ghost_has_pose: bool = false
var _ref_ghost_radius_in: float = 4.25
var _contact_pins: Array[Dictionary] = []
var _contact_pulses: Array[Dictionary] = []
var _batch_heatmap_points: Array[Dictionary] = []
var _prev_wall_contact: bool = false
var _prev_veh_contact: bool = false
var _last_path_chevron_count: int = 0
var _last_path_max_curvature: float = 0.0

var _path_rev: int = 0
var _ghost_rev: int = 0
var _heatmap_rev: int = 0

var _cached_path_pts: PackedVector2Array = PackedVector2Array()
var _cached_path_rev: int = -1
var _cached_path_surf_y: float = NAN
var _cached_path_xform: Transform3D = Transform3D.IDENTITY
var _cached_path_ribbon_segs: Array[Array] = []
var _cached_path_chevron_count: int = 0
var _cached_path_max_curvature: float = 0.0
var _cached_path_mesh_rev: int = -1
var _cached_path_lookahead_sig: String = ""

var _cached_ghost_rev: int = -1
var _cached_ghost_surf_y: float = NAN
var _cached_ghost_xform: Transform3D = Transform3D.IDENTITY
var _cached_ghost_ribbon_segs: Array[Array] = []
var _cached_ghost_mesh_rev: int = -1
var _cached_ghost_pose_sig: String = ""

var _cached_heatmap_rev: int = -1
var _cached_heatmap_surf_y: float = NAN
var _cached_heatmap_xform: Transform3D = Transform3D.IDENTITY

var _rebuild_counts: Dictionary = {
	"planned_path_ribbon": 0,
	"planned_path_mesh": 0,
	"reference_ghost_ribbon": 0,
	"reference_ghost_mesh": 0,
	"contact_heatmap": 0,
}
var _cache_hits: Dictionary = {
	"planned_path_ribbon": 0,
	"planned_path_mesh": 0,
	"reference_ghost_ribbon": 0,
	"reference_ghost_mesh": 0,
	"contact_heatmap": 0,
}


func _init() -> void:
	name = "SensorOverlay3D"
	_line_mat = StandardMaterial3D.new()
	_line_mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	_line_mat.vertex_color_use_as_albedo = true
	_line_mat.albedo_color = Color.WHITE
	_line_mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	_line_mat.cull_mode = BaseMaterial3D.CULL_DISABLED

	for key in LAYER_KEYS:
		var im := ImmediateMesh.new()
		var mi := MeshInstance3D.new()
		mi.name = "Overlay_%s" % key
		mi.mesh = im
		mi.material_override = _line_mat
		mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
		mi.visible = bool(_flags.get(key, false))
		add_child(mi)
		_layers[key] = mi
		_meshes[key] = im


func set_flags(flags: Dictionary) -> void:
	for k in LAYER_KEYS:
		if flags.has(k):
			_flags[k] = bool(flags[k])
		var mi := _layers.get(k, null) as MeshInstance3D
		if mi != null:
			mi.visible = bool(_flags[k])


func set_flag(flag_name: String, enabled: bool) -> void:
	if not (flag_name in LAYER_KEYS):
		return
	_flags[flag_name] = enabled
	var mi := _layers.get(flag_name, null) as MeshInstance3D
	if mi != null:
		mi.visible = enabled


func is_flag_enabled(flag_name: String) -> bool:
	return bool(_flags.get(flag_name, false))


func get_flags() -> Dictionary:
	return _flags.duplicate()


func get_layer_node(layer_name: String) -> MeshInstance3D:
	return _layers.get(layer_name, null) as MeshInstance3D


func get_layer_mesh(layer_name: String) -> ImmediateMesh:
	return _meshes.get(layer_name, null) as ImmediateMesh


func get_layer_vertex_count(layer_name: String) -> int:
	var im := get_layer_mesh(layer_name)
	if im == null or im.get_surface_count() == 0:
		return 0
	var arrays := im.surface_get_arrays(0)
	if arrays.size() <= Mesh.ARRAY_VERTEX or arrays[Mesh.ARRAY_VERTEX] == null:
		return 0
	return (arrays[Mesh.ARRAY_VERTEX] as PackedVector3Array).size()


func set_collider_roots(roots: Array) -> void:
	_collider_roots.clear()
	for r in roots:
		if r is Node and is_instance_valid(r):
			_collider_roots.append(r as Node)


func set_layout_model(layout: ArenaLayoutModel) -> void:
	_layout_ref = layout


func clear_driven_trail() -> void:
	_trail_points.clear()
	_ekf_trail_points.clear()
	if not _contact_pins.is_empty():
		_heatmap_rev += 1
	_contact_pins.clear()
	_contact_pulses.clear()
	_prev_wall_contact = false
	_prev_veh_contact = false
	var im := get_layer_mesh("driven_trail")
	if im != null:
		im.clear_surfaces()


func set_batch_heatmap_points(pts: Array) -> void:
	_batch_heatmap_points.clear()
	for p in pts:
		if p is Dictionary:
			_batch_heatmap_points.append((p as Dictionary).duplicate())
	_heatmap_rev += 1


func clear_batch_heatmap_points() -> void:
	if not _batch_heatmap_points.is_empty():
		_heatmap_rev += 1
	_batch_heatmap_points.clear()
	_cached_heatmap_rev = -1
	var im := get_layer_mesh("contact_heatmap")
	if im != null:
		im.clear_surfaces()


func get_revision_counters() -> Dictionary:
	return {
		"path_rev": _path_rev,
		"ghost_rev": _ghost_rev,
		"heatmap_rev": _heatmap_rev,
	}


func get_cache_stats() -> Dictionary:
	return {
		"path_rev": _path_rev,
		"ghost_rev": _ghost_rev,
		"heatmap_rev": _heatmap_rev,
		"rebuilds": _rebuild_counts.duplicate(),
		"cache_hits": _cache_hits.duplicate(),
	}


func advance_pulses(dt: float) -> void:
	if _contact_pulses.is_empty() or not is_finite(dt) or dt <= 0.0:
		return
	var kept: Array[Dictionary] = []
	for p in _contact_pulses:
		var age := float(p.get("age_s", 0.0)) + dt
		if age < PULSE_DURATION_S:
			p["age_s"] = age
			kept.append(p)
	_contact_pulses = kept


func get_active_pulse_count() -> int:
	return _contact_pulses.size()


func get_heatmap_source_count() -> int:
	return _contact_pins.size() + _batch_heatmap_points.size()


func record_ekf_trail_sample(ekf_pose_in: Vector3) -> void:
	var pt := Vector2(ekf_pose_in.x, ekf_pose_in.y)
	if not is_finite(pt.x) or not is_finite(pt.y):
		return
	if _ekf_trail_points.is_empty():
		_ekf_trail_points.append(pt)
	elif _ekf_trail_points[_ekf_trail_points.size() - 1].distance_to(pt) >= 1.0:
		if _ekf_trail_points.size() >= MAX_TRAIL_POINTS:
			_ekf_trail_points.remove_at(0)
		_ekf_trail_points.append(pt)


func set_trail_points(pts: PackedVector2Array, ekf_pts: PackedVector2Array = PackedVector2Array()) -> void:
	_trail_points.clear()
	var start_gt := maxi(0, pts.size() - MAX_TRAIL_POINTS)
	for i in range(start_gt, pts.size()):
		var p := pts[i]
		if is_finite(p.x) and is_finite(p.y):
			_trail_points.append(p)
	_ekf_trail_points.clear()
	var start_ekf := maxi(0, ekf_pts.size() - MAX_TRAIL_POINTS)
	for i in range(start_ekf, ekf_pts.size()):
		var ep := ekf_pts[i]
		if is_finite(ep.x) and is_finite(ep.y):
			_ekf_trail_points.append(ep)


func record_trail_sample(
	pose_in: Vector3,
	wall_contact: bool,
	vehicle_contact: bool,
	phase: String = "",
	ekf_pose_in: Variant = null
) -> void:
	var pt := Vector2(pose_in.x, pose_in.y)
	if not is_finite(pt.x) or not is_finite(pt.y):
		return
	if _trail_points.is_empty():
		_trail_points.append(pt)
	elif _trail_points[_trail_points.size() - 1].distance_to(pt) >= 1.0:
		if _trail_points.size() >= MAX_TRAIL_POINTS:
			_trail_points.remove_at(0)
		_trail_points.append(pt)

	if ekf_pose_in is Vector3:
		record_ekf_trail_sample(ekf_pose_in as Vector3)
	elif ekf_pose_in is Vector2:
		var ev2 := ekf_pose_in as Vector2
		record_ekf_trail_sample(Vector3(ev2.x, ev2.y, 0.0))

	var active_drive := phase in ["ENTER", "LAP", "TO_PIT", "EXIT_PIT"]
	if active_drive:
		if wall_contact and not _prev_wall_contact:
			_append_contact_pin(pt, "wall")
		if vehicle_contact and not _prev_veh_contact:
			_append_contact_pin(pt, "vehicle")
	_prev_wall_contact = wall_contact and active_drive
	_prev_veh_contact = vehicle_contact and active_drive


func _append_contact_pin(pt: Vector2, kind: String) -> void:
	if _contact_pulses.size() >= MAX_CONTACT_PULSES:
		_contact_pulses.remove_at(0)
	_contact_pulses.append({"pos": pt, "kind": kind, "age_s": 0.0})
	if not _contact_pins.is_empty():
		var last: Dictionary = _contact_pins[_contact_pins.size() - 1]
		if str(last.get("kind", "")) == kind and (last.get("pos", Vector2.ZERO) as Vector2).distance_to(pt) < 1.5:
			return
	if _contact_pins.size() >= MAX_CONTACT_PINS:
		_contact_pins.remove_at(0)
	_contact_pins.append({"pos": pt, "kind": kind})
	_heatmap_rev += 1


func get_trail_point_count() -> int:
	return _trail_points.size()


func get_ekf_trail_point_count() -> int:
	return _ekf_trail_points.size()


func set_reference_ghost_trail(
	pts: PackedVector2Array,
	ghost_pose_in: Variant = null,
	radius_in: float = 4.25
) -> void:
	var clean_pts := PackedVector2Array()
	var start_i := maxi(0, pts.size() - MAX_TRAIL_POINTS)
	for i in range(start_i, pts.size()):
		var p := pts[i]
		if is_finite(p.x) and is_finite(p.y):
			clean_pts.append(p)
	if not _packed_vec2_equal(clean_pts, _ref_ghost_points):
		_ref_ghost_points = clean_pts
		_ghost_rev += 1
	_ref_ghost_radius_in = clampf(radius_in, 2.0, 8.0)
	if ghost_pose_in is Vector3:
		var gp := ghost_pose_in as Vector3
		if is_finite(gp.x) and is_finite(gp.y) and is_finite(gp.z):
			_ref_ghost_pose_in = gp
			_ref_ghost_has_pose = true
		else:
			_ref_ghost_has_pose = false
	else:
		_ref_ghost_has_pose = false


func clear_reference_ghost() -> void:
	if not _ref_ghost_points.is_empty() or _ref_ghost_has_pose:
		_ghost_rev += 1
	_ref_ghost_points.clear()
	_ref_ghost_has_pose = false
	_cached_ghost_ribbon_segs.clear()
	_cached_ghost_mesh_rev = -1
	var im := get_layer_mesh("reference_ghost")
	if im != null:
		im.clear_surfaces()


func get_reference_ghost_point_count() -> int:
	return _ref_ghost_points.size()


func get_reference_ghost_points() -> PackedVector2Array:
	return _ref_ghost_points


func get_contact_pin_count() -> int:
	return _contact_pins.size()


func get_trail_points() -> PackedVector2Array:
	return _trail_points


func get_ekf_trail_points() -> PackedVector2Array:
	return _ekf_trail_points


func get_planned_path_chevron_count() -> int:
	return _last_path_chevron_count


func get_last_path_max_curvature() -> float:
	return _last_path_max_curvature


func get_contact_pins() -> Array[Dictionary]:
	return _contact_pins


static func _sample_polyline_at_s(pts: PackedVector2Array, cum_s: PackedFloat32Array, target_s: float) -> Vector2:
	var n := pts.size()
	if n == 0:
		return Vector2.ZERO
	if n == 1 or target_s <= 0.0:
		return pts[0]
	var total := cum_s[n - 1]
	if target_s >= total:
		return pts[n - 1]
	var lo := 0
	var hi := n - 2
	while lo < hi:
		var mid := (lo + hi) >> 1
		if cum_s[mid + 1] < target_s:
			lo = mid + 1
		else:
			hi = mid
	var seg_len := maxf(1e-6, cum_s[lo + 1] - cum_s[lo])
	var t := clampf((target_s - cum_s[lo]) / seg_len, 0.0, 1.0)
	return pts[lo].lerp(pts[lo + 1], t)


static func compute_path_segment_curvatures(pts: PackedVector2Array) -> PackedFloat32Array:
	var n := pts.size()
	var out := PackedFloat32Array()
	if n < 2:
		return out
	out.resize(n - 1)
	var cum_s := PackedFloat32Array()
	cum_s.resize(n)
	cum_s[0] = 0.0
	for i in range(1, n):
		var seg_d := pts[i - 1].distance_to(pts[i])
		if not is_finite(seg_d):
			for j in range(n - 1):
				out[j] = 0.0
			return out
		cum_s[i] = cum_s[i - 1] + seg_d
	var total_s := cum_s[n - 1]
	if not is_finite(total_s) or total_s <= 1e-4:
		for i in range(n - 1):
			out[i] = 0.0
		return out

	var half_win := 3.5
	var v_sev := PackedFloat32Array()
	v_sev.resize(n)
	for k in range(n):
		var sk := cum_s[k]
		var p_back := _sample_polyline_at_s(pts, cum_s, maxf(0.0, sk - half_win))
		var p_mid := pts[k]
		var p_fwd := _sample_polyline_at_s(pts, cum_s, minf(total_s, sk + half_win))
		var v_in := p_mid - p_back
		var v_out := p_fwd - p_mid
		if v_in.length_squared() > 1e-6 and v_out.length_squared() > 1e-6:
			var dtheta := absf(v_in.angle_to(v_out))
			v_sev[k] = clampf((dtheta - 0.06) / 0.56, 0.0, 1.0)
		else:
			v_sev[k] = 0.0

	for i in range(n - 1):
		out[i] = 0.5 * (v_sev[i] + v_sev[i + 1])
	return out


static func curvature_to_color(severity: float) -> Color:
	var s := clampf(severity, 0.0, 1.0)
	if s <= 0.5:
		return COLOR_PATH_STRAIGHT.lerp(COLOR_PATH_CURVE, s * 2.0)
	return COLOR_PATH_CURVE.lerp(COLOR_PATH_HAIRPIN, (s - 0.5) * 2.0)


func update_overlays(
	robot_state: Dictionary,
	mission_out: Dictionary,
	warnings: Array,
	world: RulesetWorld,
	arena_y: float = ArenaBuilder.ARENA_SURFACE_Y
) -> void:
	var surf_y := arena_y if is_finite(arena_y) else ArenaBuilder.ARENA_SURFACE_Y
	var inv_self := global_transform.affine_inverse() if is_inside_tree() else Transform3D.IDENTITY

	_update_tof_rays(robot_state, mission_out, surf_y, inv_self)
	_update_camera_cone(robot_state, mission_out, world, surf_y, inv_self)
	_update_planned_path(robot_state, mission_out, surf_y, inv_self)
	_update_driven_trail(robot_state, surf_y, inv_self)
	_update_reference_ghost(surf_y, inv_self)
	_update_sensed_map(robot_state, mission_out, surf_y, inv_self)
	_update_contact_heatmap(surf_y, inv_self)
	_update_clearance_gaps(robot_state, mission_out, warnings, world, surf_y, inv_self)
	_update_colliders(robot_state, inv_self)


func _update_tof_rays(
	robot_state: Dictionary,
	mission_out: Dictionary,
	surf_y: float,
	inv_self: Transform3D
) -> void:
	var im := _prepare_layer("tof_rays")
	if im == null:
		return

	var raw_hits: Variant = mission_out.get("tof_hits", robot_state.get("tof_hits", []))
	if not (raw_hits is Array) or (raw_hits as Array).is_empty():
		return

	var pose_in: Vector3 = _resolve_pose(robot_state, mission_out)
	var sensor_z_in := float(robot_state.get("sensor_height_in", 4.5))
	var segs: Array[Array] = []

	for h in (raw_hits as Array):
		if not (h is Dictionary):
			continue
		var hit: Dictionary = h
		var orig_v: Variant = hit.get("origin_world_in", null)
		var orig_in := Vector2.ZERO
		if orig_v is Vector2:
			orig_in = orig_v as Vector2
		elif hit.has("origin_local_in") and hit["origin_local_in"] is Vector2:
			orig_in = SensorSuite.to_world(pose_in, hit["origin_local_in"] as Vector2)
		else:
			continue
		var orig_w := ArenaBuilder.arena_in_to_world(orig_in.x, orig_in.y, sensor_z_in, surf_y)
		var angle_world := pose_in.z + float(hit.get("angle_local_rad", 0.0))
		var dropped := bool(hit.get("dropped", false)) or float(hit.get("range_in", -1.0)) < 0.0

		if dropped:
			var exp_in := float(hit.get("expected_in", -1.0))
			var dash_max := minf(exp_in, SensorSuite.MAX_RANGE_IN) if exp_in > 0.5 else 24.0
			var dash_len := 2.0
			var gap_len := 1.4
			var s := 0.0
			while s < dash_max:
				var e := minf(s + dash_len, dash_max)
				var p0_in := orig_in + Vector2(cos(angle_world), sin(angle_world)) * s
				var p1_in := orig_in + Vector2(cos(angle_world), sin(angle_world)) * e
				_push_seg(
					segs,
					inv_self * ArenaBuilder.arena_in_to_world(p0_in.x, p0_in.y, sensor_z_in, surf_y),
					inv_self * ArenaBuilder.arena_in_to_world(p1_in.x, p1_in.y, sensor_z_in, surf_y),
					COLOR_TOF_DROPOUT
				)
				s += dash_len + gap_len
		else:
			var hit_xy: Variant = hit.get("world_xy", null)
			var end_in: Vector2 = hit_xy as Vector2 if (hit_xy is Vector2) else orig_in + Vector2(cos(angle_world), sin(angle_world)) * float(hit.get("range_in", 0.0))
			var end_w := ArenaBuilder.arena_in_to_world(end_in.x, end_in.y, sensor_z_in, surf_y)
			var col := COLOR_TOF_VEHICLE if bool(hit.get("is_vehicle", false)) else COLOR_TOF_WALL
			_push_seg(segs, inv_self * orig_w, inv_self * end_w, col)
			var tick := 0.55 * ArenaBuilder.IN_TO_M
			_push_seg(segs, inv_self * (end_w + Vector3(-tick, 0.0, 0.0)), inv_self * (end_w + Vector3(tick, 0.0, 0.0)), col)
			_push_seg(segs, inv_self * (end_w + Vector3(0.0, 0.0, -tick)), inv_self * (end_w + Vector3(0.0, 0.0, tick)), col)

	_commit_segments(im, segs)


func _update_camera_cone(
	robot_state: Dictionary,
	mission_out: Dictionary,
	world: RulesetWorld,
	surf_y: float,
	inv_self: Transform3D
) -> void:
	var im := _prepare_layer("camera_cone")
	if im == null:
		return
	if not robot_state.has("pose_in") and not mission_out.has("pose_in"):
		return
	if robot_state.has("has_camera") and not bool(robot_state["has_camera"]):
		return
	if str(robot_state.get("camera_mode", "")) == "onboard":
		return

	var pose_in: Vector3 = _resolve_pose(robot_state, mission_out)
	var sensor_z_in := float(robot_state.get("sensor_height_in", 4.5))
	var cam_fwd_in := SensorSuite.get_camera_forward_in(float(robot_state.get("chassis_length_in", 10.0)))
	var cam_orig_in := SensorSuite.to_world(pose_in, Vector2(cam_fwd_in, 0.0))
	var orig_w := inv_self * ArenaBuilder.arena_in_to_world(cam_orig_in.x, cam_orig_in.y, sensor_z_in, surf_y)
	var segs: Array[Array] = []

	var fov := SensorSuite.CAMERA_FOV_RAD
	var max_r := SensorSuite.CAMERA_MAX_RANGE_IN
	var arc_steps := 12
	var prev_arc := Vector3.ZERO
	for i in range(arc_steps + 1):
		var frac := float(i) / float(arc_steps)
		var ang := pose_in.z - fov + 2.0 * fov * frac
		var pt_in := cam_orig_in + Vector2(cos(ang), sin(ang)) * max_r
		var pt_w := inv_self * ArenaBuilder.arena_in_to_world(pt_in.x, pt_in.y, sensor_z_in, surf_y)
		if i == 0 or i == arc_steps:
			_push_seg(segs, orig_w, pt_w, COLOR_CAM_FRUSTUM)
			var floor_pt := inv_self * ArenaBuilder.arena_in_to_world(pt_in.x, pt_in.y, 0.25, surf_y)
			_push_seg(segs, orig_w, floor_pt, Color(COLOR_CAM_FRUSTUM.r, COLOR_CAM_FRUSTUM.g, COLOR_CAM_FRUSTUM.b, 0.38))
			_push_seg(segs, pt_w, floor_pt, Color(COLOR_CAM_FRUSTUM.r, COLOR_CAM_FRUSTUM.g, COLOR_CAM_FRUSTUM.b, 0.38))
		if i > 0:
			_push_seg(segs, prev_arc, pt_w, COLOR_CAM_FRUSTUM)
		prev_arc = pt_w

	# Center optical axis line (dashed short guide)
	var fwd_end_in := cam_orig_in + Vector2(cos(pose_in.z), sin(pose_in.z)) * (max_r * 0.35)
	_push_seg(segs, orig_w, inv_self * ArenaBuilder.arena_in_to_world(fwd_end_in.x, fwd_end_in.y, sensor_z_in, surf_y), COLOR_CAM_FRUSTUM)

	# AprilTag & start-flag sightlines
	var cam_read: Dictionary = mission_out.get("camera_read", {})
	if cam_read.is_empty() and world != null:
		cam_read = SensorSuite.read_camera(pose_in, world.tag_pose_in, world.assigned_box, world.flag_pose_in, false, cam_fwd_in)

	if bool(cam_read.get("tag_visible", false)):
		var tr := float(cam_read.get("tag_range_in", -1.0))
		var tb := float(cam_read.get("tag_bearing_rad", 0.0))
		var tag_pt_in: Vector2 = cam_orig_in + Vector2(cos(pose_in.z + tb), sin(pose_in.z + tb)) * tr if tr > 0.0 else (world.tag_pose_in if world != null else cam_orig_in)
		var tag_w := inv_self * ArenaBuilder.arena_in_to_world(tag_pt_in.x, tag_pt_in.y, 6.0, surf_y)
		_push_seg(segs, orig_w, tag_w, COLOR_CAM_TAG_LOCK)
		_add_cross_marker(segs, tag_w, 0.025, COLOR_CAM_TAG_LOCK)

	if bool(cam_read.get("flag_visible", false)):
		var fr := float(cam_read.get("flag_range_in", -1.0))
		var fb := float(cam_read.get("flag_bearing_rad", 0.0))
		var flag_pt_in: Vector2 = cam_orig_in + Vector2(cos(pose_in.z + fb), sin(pose_in.z + fb)) * fr if fr > 0.0 else (world.flag_pose_in if world != null else cam_orig_in)
		var flag_w := inv_self * ArenaBuilder.arena_in_to_world(flag_pt_in.x, flag_pt_in.y, 7.5, surf_y)
		var fcol := COLOR_CAM_FLAG_UP if bool(cam_read.get("flag_up", false)) else COLOR_CAM_FLAG_DOWN
		_push_seg(segs, orig_w, flag_w, fcol)
		_add_cross_marker(segs, flag_w, 0.025, fcol)

	_commit_segments(im, segs)


static func _packed_vec2_equal(a: PackedVector2Array, b: PackedVector2Array) -> bool:
	var n := a.size()
	if n != b.size():
		return false
	for i in range(n):
		if not a[i].is_equal_approx(b[i]):
			return false
	return true


func _update_planned_path(
	robot_state: Dictionary,
	mission_out: Dictionary,
	surf_y: float,
	inv_self: Transform3D
) -> void:
	var im := _meshes.get("planned_path", null) as ImmediateMesh
	var mi := _layers.get("planned_path", null) as MeshInstance3D
	if im == null or mi == null:
		return
	var enabled := bool(_flags.get("planned_path", false))
	mi.visible = enabled
	if not enabled:
		_last_path_chevron_count = 0
		_last_path_max_curvature = 0.0
		if im.get_surface_count() > 0:
			im.clear_surfaces()
		_cached_path_mesh_rev = -1
		return

	var raw_pts: Variant = mission_out.get("planned_path_in", [])
	var pts := PackedVector2Array()
	if raw_pts is PackedVector2Array:
		for item in (raw_pts as PackedVector2Array):
			if is_finite(item.x) and is_finite(item.y):
				pts.append(item)
	elif raw_pts is Array:
		for item in (raw_pts as Array):
			if item is Vector2:
				var p2 := item as Vector2
				if is_finite(p2.x) and is_finite(p2.y):
					pts.append(p2)
	if pts.size() < 2:
		_last_path_chevron_count = 0
		_last_path_max_curvature = 0.0
		if not _cached_path_pts.is_empty():
			_path_rev += 1
			_cached_path_pts = PackedVector2Array()
			_cached_path_ribbon_segs.clear()
			_cached_path_chevron_count = 0
			_cached_path_max_curvature = 0.0
		if im.get_surface_count() > 0:
			im.clear_surfaces()
		_cached_path_mesh_rev = -1
		return

	if not _packed_vec2_equal(pts, _cached_path_pts):
		_path_rev += 1
		_cached_path_pts = pts.duplicate()
		_cached_path_rev = -1

	var z_in := 0.30
	if _cached_path_rev != _path_rev or not is_equal_approx(_cached_path_surf_y, surf_y) or not _cached_path_xform.is_equal_approx(inv_self):
		var sevs := compute_path_segment_curvatures(pts)
		var total_len := 0.0
		for i in range(pts.size() - 1):
			total_len += pts[i].distance_to(pts[i + 1])

		var ribbon_segs: Array[Array] = []
		var accum_s := 0.0
		var next_chev_s := 5.0
		var chev_stop_s := maxf(0.0, total_len - 2.0)
		var chev_cnt := 0
		var max_curv := 0.0

		for i in range(pts.size() - 1):
			var a := pts[i]
			var b := pts[i + 1]
			var sev := float(sevs[i]) if i < sevs.size() else 0.0
			max_curv = maxf(max_curv, sev)
			var seg_col := curvature_to_color(sev)
			var pa := inv_self * ArenaBuilder.arena_in_to_world(a.x, a.y, z_in, surf_y)
			var pb := inv_self * ArenaBuilder.arena_in_to_world(b.x, b.y, z_in, surf_y)
			_push_seg(ribbon_segs, pa, pb, seg_col)

			var seg_len := a.distance_to(b)
			if seg_len > 1e-4:
				var fwd := (b - a) / seg_len
				var perp := Vector2(-fwd.y, fwd.x)
				var chev_col := seg_col.lightened(0.22)
				while next_chev_s <= accum_s + seg_len and next_chev_s <= chev_stop_s:
					var local_t := clampf((next_chev_s - accum_s) / seg_len, 0.0, 1.0)
					var tip_in := a.lerp(b, local_t)
					var wing_l := tip_in - fwd * PATH_CHEVRON_BACK_IN + perp * PATH_CHEVRON_HALF_W_IN
					var wing_r := tip_in - fwd * PATH_CHEVRON_BACK_IN - perp * PATH_CHEVRON_HALF_W_IN
					var tip_w := inv_self * ArenaBuilder.arena_in_to_world(tip_in.x, tip_in.y, z_in + 0.04, surf_y)
					var wl_w := inv_self * ArenaBuilder.arena_in_to_world(wing_l.x, wing_l.y, z_in + 0.04, surf_y)
					var wr_w := inv_self * ArenaBuilder.arena_in_to_world(wing_r.x, wing_r.y, z_in + 0.04, surf_y)
					_push_seg(ribbon_segs, wl_w, tip_w, chev_col)
					_push_seg(ribbon_segs, wr_w, tip_w, chev_col)
					chev_cnt += 1
					next_chev_s += PATH_CHEVRON_SPACING_IN
			accum_s += seg_len

		_cached_path_ribbon_segs = ribbon_segs
		_cached_path_chevron_count = chev_cnt
		_cached_path_max_curvature = max_curv
		_cached_path_rev = _path_rev
		_cached_path_surf_y = surf_y
		_cached_path_xform = inv_self
		_cached_path_mesh_rev = -1
		_rebuild_counts["planned_path_ribbon"] = int(_rebuild_counts.get("planned_path_ribbon", 0)) + 1
	else:
		_cache_hits["planned_path_ribbon"] = int(_cache_hits.get("planned_path_ribbon", 0)) + 1

	_last_path_chevron_count = _cached_path_chevron_count
	_last_path_max_curvature = _cached_path_max_curvature

	# Lookahead marker (explicit lookahead_in or 4.0 in ahead of nearest route point)
	var pose_in: Vector3 = _resolve_pose(robot_state, mission_out)
	var lookahead_pt := pts[pts.size() - 1]
	if mission_out.has("lookahead_in") and mission_out["lookahead_in"] is Vector2:
		lookahead_pt = mission_out["lookahead_in"] as Vector2
	else:
		lookahead_pt = _compute_lookahead_point(pts, Vector2(pose_in.x, pose_in.y), 4.0)
	var has_pose := robot_state.has("pose_in") or mission_out.has("pose_in")
	var look_sig := "%.3f,%.3f|%s|%.3f,%.3f" % [lookahead_pt.x, lookahead_pt.y, "1" if has_pose else "0", pose_in.x, pose_in.y]
	if _cached_path_mesh_rev == _path_rev and _cached_path_lookahead_sig == look_sig and im.get_surface_count() > 0:
		_cache_hits["planned_path_mesh"] = int(_cache_hits.get("planned_path_mesh", 0)) + 1
		return

	var segs: Array[Array] = _cached_path_ribbon_segs.duplicate()
	var look_w := inv_self * ArenaBuilder.arena_in_to_world(lookahead_pt.x, lookahead_pt.y, z_in + 0.4, surf_y)
	_add_cross_marker(segs, look_w, 0.035, COLOR_LOOKAHEAD)
	if has_pose:
		var r_w := inv_self * ArenaBuilder.arena_in_to_world(pose_in.x, pose_in.y, z_in + 0.4, surf_y)
		_push_seg(segs, r_w, look_w, COLOR_LOOKAHEAD)

	im.clear_surfaces()
	_commit_segments(im, segs)
	_cached_path_mesh_rev = _path_rev
	_cached_path_lookahead_sig = look_sig
	_rebuild_counts["planned_path_mesh"] = int(_rebuild_counts.get("planned_path_mesh", 0)) + 1


func _update_driven_trail(robot_state: Dictionary, surf_y: float, inv_self: Transform3D) -> void:
	var im := _prepare_layer("driven_trail")
	if im == null:
		return
	var show_ekf_trail := bool(robot_state.get("ekf_ghost_visible", false)) or bool(robot_state.get("replay_active", false))
	var has_ekf_trail := show_ekf_trail and _ekf_trail_points.size() >= 2
	if _trail_points.size() < 2 and not has_ekf_trail and _contact_pins.is_empty() and _contact_pulses.is_empty():
		return

	var segs: Array[Array] = []
	var z_trail := 0.42
	for i in range(_trail_points.size() - 1):
		var a := _trail_points[i]
		var b := _trail_points[i + 1]
		var pa := inv_self * ArenaBuilder.arena_in_to_world(a.x, a.y, z_trail, surf_y)
		var pb := inv_self * ArenaBuilder.arena_in_to_world(b.x, b.y, z_trail, surf_y)
		_push_seg(segs, pa, pb, COLOR_DRIVEN_TRAIL)

	# Wave 73: EKF-estimated ghost trail (dashed violet ribbon alongside ground-truth driven trail)
	if has_ekf_trail:
		var z_ekf := 0.50
		var in_dash := true
		var rem_phase := EKF_DASH_LEN_IN
		for i in range(_ekf_trail_points.size() - 1):
			var ea := _ekf_trail_points[i]
			var eb := _ekf_trail_points[i + 1]
			var slen := ea.distance_to(eb)
			if not is_finite(slen) or slen <= 1e-4:
				continue
			var dir := (eb - ea) / slen
			var cur := 0.0
			var guard := 0
			var max_steps := mini(1024, maxi(64, int(ceilf(slen / 0.25)) + 4))
			while cur < slen - 1e-4 and guard < max_steps:
				guard += 1
				var step_d := minf(rem_phase, slen - cur)
				if in_dash and step_d > 1e-4:
					var p0 := ea + dir * cur
					var p1 := ea + dir * (cur + step_d)
					var w0 := inv_self * ArenaBuilder.arena_in_to_world(p0.x, p0.y, z_ekf, surf_y)
					var w1 := inv_self * ArenaBuilder.arena_in_to_world(p1.x, p1.y, z_ekf, surf_y)
					_push_seg(segs, w0, w1, COLOR_EKF_TRAIL)
				cur += step_d
				rem_phase -= step_d
				if rem_phase <= 1e-4:
					in_dash = not in_dash
					rem_phase = EKF_DASH_LEN_IN if in_dash else EKF_GAP_LEN_IN

	for pin in _contact_pins:
		var pos: Vector2 = pin.get("pos", Vector2.ZERO)
		var is_veh := str(pin.get("kind", "wall")) == "vehicle"
		var col := COLOR_CONTACT_VEHICLE if is_veh else COLOR_CONTACT_WALL
		var h_in := 3.2 if is_veh else 2.6
		var base_w := inv_self * ArenaBuilder.arena_in_to_world(pos.x, pos.y, 0.35, surf_y)
		var top_w := inv_self * ArenaBuilder.arena_in_to_world(pos.x, pos.y, h_in, surf_y)
		_push_seg(segs, base_w, top_w, col)
		_add_cross_marker(segs, base_w, 0.028, col)
		_add_cross_marker(segs, top_w, 0.022, col)

	# Wave 49: Animated expanding contact impact pulse rings (0.85 s fade-out)
	for pulse in _contact_pulses:
		var ppos: Vector2 = pulse.get("pos", Vector2.ZERO)
		var frac := clampf(float(pulse.get("age_s", 0.0)) / PULSE_DURATION_S, 0.0, 1.0)
		var is_veh_p := str(pulse.get("kind", "wall")) == "vehicle"
		var base_c := COLOR_CONTACT_VEHICLE if is_veh_p else COLOR_CONTACT_WALL
		var fade_c := Color(base_c.r, base_c.g, base_c.b, (1.0 - frac) * 0.92)
		var rad_in := 1.2 + 5.2 * frac
		var ring_steps := 16
		var prev_p := Vector3.ZERO
		for s in range(ring_steps + 1):
			var ang := TAU * float(s) / float(ring_steps)
			var rx := ppos.x + cos(ang) * rad_in
			var ry := ppos.y + sin(ang) * rad_in
			var cur_p := inv_self * ArenaBuilder.arena_in_to_world(rx, ry, 0.55 + 0.6 * frac, surf_y)
			if s > 0:
				_push_seg(segs, prev_p, cur_p, fade_c)
			prev_p = cur_p

	_commit_segments(im, segs)


func _update_reference_ghost(surf_y: float, inv_self: Transform3D) -> void:
	var im := _meshes.get("reference_ghost", null) as ImmediateMesh
	var mi := _layers.get("reference_ghost", null) as MeshInstance3D
	if im == null or mi == null:
		return
	var enabled := bool(_flags.get("reference_ghost", false))
	mi.visible = enabled
	if not enabled:
		if im.get_surface_count() > 0:
			im.clear_surfaces()
		_cached_ghost_mesh_rev = -1
		return
	if _ref_ghost_points.size() < 2 and not _ref_ghost_has_pose:
		if im.get_surface_count() > 0:
			im.clear_surfaces()
		_cached_ghost_mesh_rev = -1
		return

	var z_ghost := 0.58
	if _cached_ghost_rev != _ghost_rev or not is_equal_approx(_cached_ghost_surf_y, surf_y) or not _cached_ghost_xform.is_equal_approx(inv_self):
		var ribbon_segs: Array[Array] = []
		if _ref_ghost_points.size() >= 2:
			var in_dash := true
			var rem_phase := REF_GHOST_DASH_LEN_IN
			for i in range(_ref_ghost_points.size() - 1):
				var ga := _ref_ghost_points[i]
				var gb := _ref_ghost_points[i + 1]
				var slen := ga.distance_to(gb)
				if not is_finite(slen) or slen <= 1e-4:
					continue
				var dir := (gb - ga) / slen
				var cur := 0.0
				var guard := 0
				var max_steps := mini(1024, maxi(64, int(ceilf(slen / 0.25)) + 4))
				while cur < slen - 1e-4 and guard < max_steps:
					guard += 1
					var step_d := minf(rem_phase, slen - cur)
					if in_dash and step_d > 1e-4:
						var p0 := ga + dir * cur
						var p1 := ga + dir * (cur + step_d)
						var w0 := inv_self * ArenaBuilder.arena_in_to_world(p0.x, p0.y, z_ghost, surf_y)
						var w1 := inv_self * ArenaBuilder.arena_in_to_world(p1.x, p1.y, z_ghost, surf_y)
						_push_seg(ribbon_segs, w0, w1, COLOR_REF_GHOST_TRAIL)
					cur += step_d
					rem_phase -= step_d
					if rem_phase <= 1e-4:
						in_dash = not in_dash
						rem_phase = REF_GHOST_DASH_LEN_IN if in_dash else REF_GHOST_GAP_LEN_IN
			# Finish pin marker at end of reference ghost trajectory
			var end_pt := _ref_ghost_points[_ref_ghost_points.size() - 1]
			var end_lo := inv_self * ArenaBuilder.arena_in_to_world(end_pt.x, end_pt.y, z_ghost, surf_y)
			var end_hi := inv_self * ArenaBuilder.arena_in_to_world(end_pt.x, end_pt.y, z_ghost + 3.2, surf_y)
			_push_seg(ribbon_segs, end_lo, end_hi, COLOR_REF_GHOST_MARKER)
			_add_cross_marker(ribbon_segs, end_hi, 0.032, COLOR_REF_GHOST_MARKER)
		_cached_ghost_ribbon_segs = ribbon_segs
		_cached_ghost_rev = _ghost_rev
		_cached_ghost_surf_y = surf_y
		_cached_ghost_xform = inv_self
		_cached_ghost_mesh_rev = -1
		_rebuild_counts["reference_ghost_ribbon"] = int(_rebuild_counts.get("reference_ghost_ribbon", 0)) + 1
	else:
		_cache_hits["reference_ghost_ribbon"] = int(_cache_hits.get("reference_ghost_ribbon", 0)) + 1

	var pose_sig := "%s|%.3f,%.3f,%.3f|%.2f" % [
		"1" if _ref_ghost_has_pose else "0",
		_ref_ghost_pose_in.x,
		_ref_ghost_pose_in.y,
		_ref_ghost_pose_in.z,
		_ref_ghost_radius_in,
	]
	if _cached_ghost_mesh_rev == _ghost_rev and _cached_ghost_pose_sig == pose_sig and im.get_surface_count() > 0:
		_cache_hits["reference_ghost_mesh"] = int(_cache_hits.get("reference_ghost_mesh", 0)) + 1
		return

	var segs: Array[Array] = _cached_ghost_ribbon_segs.duplicate()
	# Synchronized time-matched ghost footprint ring + heading indicator
	if _ref_ghost_has_pose:
		var gx := _ref_ghost_pose_in.x
		var gy := _ref_ghost_pose_in.y
		var gyaw := _ref_ghost_pose_in.z
		var ring_steps := 20
		var z_ring := 1.15
		var prev_p := Vector3.ZERO
		for s in range(ring_steps + 1):
			var ang := TAU * float(s) / float(ring_steps)
			var cur_p := inv_self * ArenaBuilder.arena_in_to_world(
				gx + cos(ang) * _ref_ghost_radius_in,
				gy + sin(ang) * _ref_ghost_radius_in,
				z_ring,
				surf_y
			)
			if s > 0:
				_push_seg(segs, prev_p, cur_p, COLOR_REF_GHOST_MARKER)
			prev_p = cur_p
		var ctr_w := inv_self * ArenaBuilder.arena_in_to_world(gx, gy, z_ring, surf_y)
		var nose_w := inv_self * ArenaBuilder.arena_in_to_world(
			gx + cos(gyaw) * (_ref_ghost_radius_in + 1.8),
			gy + sin(gyaw) * (_ref_ghost_radius_in + 1.8),
			z_ring,
			surf_y
		)
		_push_seg(segs, ctr_w, nose_w, COLOR_REF_GHOST_MARKER)

	im.clear_surfaces()
	_commit_segments(im, segs)
	_cached_ghost_mesh_rev = _ghost_rev
	_cached_ghost_pose_sig = pose_sig
	_rebuild_counts["reference_ghost_mesh"] = int(_rebuild_counts.get("reference_ghost_mesh", 0)) + 1


func _update_contact_heatmap(surf_y: float, inv_self: Transform3D) -> void:
	var im := _meshes.get("contact_heatmap", null) as ImmediateMesh
	var mi := _layers.get("contact_heatmap", null) as MeshInstance3D
	if im == null or mi == null:
		return
	var enabled := bool(_flags.get("contact_heatmap", false))
	mi.visible = enabled
	if not enabled:
		if im.get_surface_count() > 0:
			im.clear_surfaces()
		_cached_heatmap_rev = -1
		return
	if _cached_heatmap_rev == _heatmap_rev and is_equal_approx(_cached_heatmap_surf_y, surf_y) and _cached_heatmap_xform.is_equal_approx(inv_self):
		_cache_hits["contact_heatmap"] = int(_cache_hits.get("contact_heatmap", 0)) + 1
		return

	im.clear_surfaces()
	_cached_heatmap_rev = _heatmap_rev
	_cached_heatmap_surf_y = surf_y
	_cached_heatmap_xform = inv_self
	_rebuild_counts["contact_heatmap"] = int(_rebuild_counts.get("contact_heatmap", 0)) + 1

	var cells: Dictionary = {}
	var max_hits := 1
	for pin in _contact_pins:
		var pos: Vector2 = pin.get("pos", Vector2.ZERO)
		var gx := int(floorf(clampf(pos.x, 0.0, 95.9) / HEATMAP_CELL_IN))
		var gy := int(floorf(clampf(pos.y, 0.0, 47.9) / HEATMAP_CELL_IN))
		var key := Vector2i(gx, gy)
		var entry: Dictionary = cells.get(key, {"hits": 0, "veh": 0})
		entry["hits"] = int(entry["hits"]) + 1
		if str(pin.get("kind", "wall")) == "vehicle":
			entry["veh"] = int(entry["veh"]) + 1
		cells[key] = entry
		max_hits = maxi(max_hits, int(entry["hits"]))
	for bp in _batch_heatmap_points:
		var bx := float(bp.get("x_in", 0.0))
		var by := float(bp.get("y_in", 0.0))
		var gx := int(floorf(clampf(bx, 0.0, 95.9) / HEATMAP_CELL_IN))
		var gy := int(floorf(clampf(by, 0.0, 47.9) / HEATMAP_CELL_IN))
		var key := Vector2i(gx, gy)
		var entry: Dictionary = cells.get(key, {"hits": 0, "veh": 0})
		entry["hits"] = int(entry["hits"]) + 1
		if str(bp.get("kind", "wall")) == "vehicle":
			entry["veh"] = int(entry["veh"]) + 1
		cells[key] = entry
		max_hits = maxi(max_hits, int(entry["hits"]))
	if cells.is_empty():
		return

	var segs: Array[Array] = []
	var z_hm := 0.36
	var pad := 0.25
	for key in cells.keys():
		var k: Vector2i = key as Vector2i
		var e: Dictionary = cells[key]
		var hits := int(e["hits"])
		var intensity := clampf(float(hits) / float(maxi(1, max_hits)), 0.25, 1.0)
		var col := COLOR_CONTACT_WALL.lerp(COLOR_CONTACT_VEHICLE, intensity)
		col.a = lerpf(0.55, 0.96, intensity)
		var x0 := float(k.x) * HEATMAP_CELL_IN + pad
		var y0 := float(k.y) * HEATMAP_CELL_IN + pad
		var x1 := float(k.x + 1) * HEATMAP_CELL_IN - pad
		var y1 := float(k.y + 1) * HEATMAP_CELL_IN - pad
		var p0 := inv_self * ArenaBuilder.arena_in_to_world(x0, y0, z_hm, surf_y)
		var p1 := inv_self * ArenaBuilder.arena_in_to_world(x1, y0, z_hm, surf_y)
		var p2 := inv_self * ArenaBuilder.arena_in_to_world(x1, y1, z_hm, surf_y)
		var p3 := inv_self * ArenaBuilder.arena_in_to_world(x0, y1, z_hm, surf_y)
		_push_seg(segs, p0, p1, col)
		_push_seg(segs, p1, p2, col)
		_push_seg(segs, p2, p3, col)
		_push_seg(segs, p3, p0, col)
		_push_seg(segs, p0, p2, col)
		_push_seg(segs, p1, p3, col)
	_commit_segments(im, segs)


func _update_sensed_map(
	robot_state: Dictionary,
	mission_out: Dictionary,
	surf_y: float,
	inv_self: Transform3D
) -> void:
	var im := _prepare_layer("sensed_map")
	if im == null:
		return
	var ctrl_mode := str(robot_state.get("controller_mode", ""))
	if not ctrl_mode.is_empty() and ctrl_mode != "sensed_recovery":
		return
	var raw_sv: Variant = mission_out.get("sensed_vehicles", [])
	if not (raw_sv is Array) or (raw_sv as Array).is_empty():
		return

	var segs: Array[Array] = []
	var z_lo := 0.55
	var z_hi := 4.35
	for item in (raw_sv as Array):
		if not (item is Dictionary):
			continue
		var sv: Dictionary = item as Dictionary
		var cx := float(sv.get("cx_in", sv.get("cx", 0.0)))
		var cy := float(sv.get("cy_in", sv.get("cy", 0.0)))
		var half_l := 0.5 * maxf(2.0, float(sv.get("length_in", 5.0)))
		var half_w := 0.5 * maxf(2.0, float(sv.get("width_in", 4.2)))
		var x0 := cx - half_l
		var x1 := cx + half_l
		var y0 := cy - half_w
		var y1 := cy + half_w
		_add_footprint_box(segs, x0, x1, y0, y1, z_lo, surf_y, inv_self, COLOR_SENSED_MAP)
		_add_footprint_box(segs, x0, x1, y0, y1, z_hi, surf_y, inv_self, COLOR_SENSED_MAP)
		for corner in [Vector2(x0, y0), Vector2(x1, y0), Vector2(x1, y1), Vector2(x0, y1)]:
			var p_lo := inv_self * ArenaBuilder.arena_in_to_world(corner.x, corner.y, z_lo, surf_y)
			var p_hi := inv_self * ArenaBuilder.arena_in_to_world(corner.x, corner.y, z_hi, surf_y)
			_push_seg(segs, p_lo, p_hi, COLOR_SENSED_MAP)
		var c_w := inv_self * ArenaBuilder.arena_in_to_world(cx, cy, z_hi + 0.35, surf_y)
		_add_cross_marker(segs, c_w, 0.032, COLOR_SENSED_MAP)

	_commit_segments(im, segs)


func _update_clearance_gaps(
	robot_state: Dictionary,
	mission_out: Dictionary,
	warnings: Array,
	world: RulesetWorld,
	surf_y: float,
	inv_self: Transform3D
) -> void:
	var im := _prepare_layer("clearance_gaps")
	if im == null:
		return

	var layout := _resolve_layout(robot_state)
	var segs: Array[Array] = []
	var z_in := 0.45

	for w in warnings:
		if not (w is Dictionary):
			continue
		var wd: Dictionary = w
		var side := str(wd.get("side", "low"))
		var band := world.corridor_y(side) if world != null else (Vector2(1.0, 23.5) if side == "low" else Vector2(24.5, 47.0))
		var item_id := str(wd.get("item_id", ""))
		var bounds := _resolve_warning_bounds(wd, item_id, layout, world)

		if item_id.contains("+"):
			var parts := item_id.split("+")
			var b_a := _resolve_warning_bounds(wd, parts[0], layout, world)
			var b_b := _resolve_warning_bounds(wd, parts[1], layout, world) if parts.size() > 1 else {}
			if not b_a.is_empty() and not b_b.is_empty():
				for b in [b_a, b_b]:
					_add_footprint_box(segs, float(b["x0"]), float(b["x1"]), float(b["y0"]), float(b["y1"]), z_in, surf_y, inv_self, COLOR_CLEARANCE_WARN)
				var lo_b := b_a if float(b_a["y0"]) <= float(b_b["y0"]) else b_b
				var hi_b := b_b if lo_b == b_a else b_a
				var mid_x := 0.5 * (maxf(float(lo_b["x0"]), float(hi_b["x0"])) + minf(float(lo_b["x1"]), float(hi_b["x1"])))
				if not is_finite(mid_x):
					mid_x = 0.5 * (float(lo_b["x0"]) + float(lo_b["x1"]))
				_add_bracket_y(segs, mid_x, band.x, float(lo_b["y0"]), z_in, surf_y, inv_self, COLOR_CLEARANCE_WARN)
				_add_bracket_y(segs, mid_x, float(lo_b["y1"]), float(hi_b["y0"]), z_in, surf_y, inv_self, COLOR_CLEARANCE_WARN)
				_add_bracket_y(segs, mid_x, float(hi_b["y1"]), band.y, z_in, surf_y, inv_self, COLOR_CLEARANCE_WARN)
				continue

		if not bounds.is_empty():
			var ox0 := float(bounds["x0"])
			var ox1 := float(bounds["x1"])
			var oy0 := float(bounds["y0"])
			var oy1 := float(bounds["y1"])
			var cx := 0.5 * (ox0 + ox1)

			_add_footprint_box(segs, ox0, ox1, oy0, oy1, z_in, surf_y, inv_self, COLOR_CLEARANCE_WARN)

			# Clearance caliper brackets to low/high corridor boundaries
			_add_bracket_y(segs, cx, band.x, oy0, z_in, surf_y, inv_self, COLOR_CLEARANCE_WARN)
			_add_bracket_y(segs, cx, oy1, band.y, z_in, surf_y, inv_self, COLOR_CLEARANCE_WARN)
		else:
			var fallback_gap := clampf(float(wd.get("max_gap_in", 6.0)), 1.0, absf(band.y - band.x))
			_add_bracket_y(segs, 62.0, band.x, band.x + fallback_gap, z_in, surf_y, inv_self, COLOR_CLEARANCE_WARN)

	# Wave 68: Live color-coded 3D proximity clearance brackets (robot hull -> nearest gray wall & plush obstacle)
	var raw_cm: Variant = mission_out.get("clearance_margins", {})
	if raw_cm is Dictionary and not (raw_cm as Dictionary).is_empty():
		var cm: Dictionary = raw_cm as Dictionary
		var cw := float(cm.get("cur_wall_in", -1.0))
		var wb: Variant = cm.get("wall_bracket", [])
		if cw >= 0.0 and cw <= PROX_BRACKET_MAX_IN and wb is Array and (wb as Array).size() == 2:
			var wa := _to_vec2_pt((wb as Array)[0])
			var wb_pt := _to_vec2_pt((wb as Array)[1])
			_add_proximity_bracket(segs, wa, wb_pt, cw, 1.65, surf_y, inv_self)
		var cv := float(cm.get("cur_veh_in", -1.0))
		var vb: Variant = cm.get("veh_bracket", [])
		if cv >= 0.0 and cv <= PROX_BRACKET_MAX_IN and vb is Array and (vb as Array).size() == 2:
			var va := _to_vec2_pt((vb as Array)[0])
			var vb_pt := _to_vec2_pt((vb as Array)[1])
			_add_proximity_bracket(segs, va, vb_pt, cv, 2.05, surf_y, inv_self)

	_commit_segments(im, segs)


static func _to_vec2_pt(v: Variant) -> Vector2:
	if v is Vector2:
		return v as Vector2
	if v is Array and (v as Array).size() >= 2:
		return Vector2(float((v as Array)[0]), float((v as Array)[1]))
	return Vector2.ZERO


func _add_proximity_bracket(
	segs: Array[Array],
	pa_in: Vector2,
	pb_in: Vector2,
	dist_in: float,
	z_in: float,
	surf_y: float,
	inv_self: Transform3D
) -> void:
	var col := COLOR_PROX_DANGER if dist_in < 0.30 else (COLOR_PROX_CAUTION if dist_in < 1.00 else COLOR_PROX_SAFE)
	var pa_w := inv_self * ArenaBuilder.arena_in_to_world(pa_in.x, pa_in.y, z_in, surf_y)
	var pb_w := inv_self * ArenaBuilder.arena_in_to_world(pb_in.x, pb_in.y, z_in, surf_y)
	_push_seg(segs, pa_w, pb_w, col)
	var d_vec := pb_in - pa_in
	var perp := Vector2(-d_vec.y, d_vec.x).normalized() if d_vec.length_squared() > 1e-6 else Vector2(0.0, 1.0)
	var cap := 0.85
	for end_pt in [pa_in, pb_in]:
		var c0 := inv_self * ArenaBuilder.arena_in_to_world((end_pt as Vector2).x - perp.x * cap, (end_pt as Vector2).y - perp.y * cap, z_in, surf_y)
		var c1 := inv_self * ArenaBuilder.arena_in_to_world((end_pt as Vector2).x + perp.x * cap, (end_pt as Vector2).y + perp.y * cap, z_in, surf_y)
		_push_seg(segs, c0, c1, col)
	var mid_w := 0.5 * (pa_w + pb_w)
	_add_cross_marker(segs, mid_w, 0.014, col)


func _update_colliders(robot_state: Dictionary, inv_self: Transform3D) -> void:
	var im := _prepare_layer("colliders")
	if im == null:
		return

	var roots: Array[Node] = []
	var state_roots: Variant = robot_state.get("collider_roots", null)
	if state_roots is Array:
		for r in (state_roots as Array):
			if r is Node and is_instance_valid(r):
				roots.append(r as Node)
	elif not _collider_roots.is_empty():
		for r in _collider_roots:
			if is_instance_valid(r):
				roots.append(r)
	elif get_parent() != null:
		for sib in get_parent().get_children():
			if (sib is ArenaBuilder or sib is RobotRig3D) and is_instance_valid(sib):
				roots.append(sib)

	if roots.is_empty():
		return

	var segs: Array[Array] = []
	for root_node in roots:
		var is_robot := (root_node is RobotRig3D)
		var stack: Array[Node] = [root_node]
		while not stack.is_empty():
			var cur: Node = stack.pop_back()
			if cur is CollisionShape3D:
				var cs := cur as CollisionShape3D
				if not cs.disabled and cs.shape != null:
					var col := COLOR_COLLIDER_ROBOT if (is_robot or _belongs_to_robot(cs)) else _arena_collider_color(cs)
					var xf := inv_self * _node_world_transform(cs, root_node)
					_append_shape_wireframe(segs, cs.shape, xf, col)
			for ch in cur.get_children():
				stack.append(ch)

	_commit_segments(im, segs)


func _prepare_layer(layer_name: String) -> ImmediateMesh:
	var im := _meshes.get(layer_name, null) as ImmediateMesh
	var mi := _layers.get(layer_name, null) as MeshInstance3D
	if im == null or mi == null:
		return null
	im.clear_surfaces()
	var enabled := bool(_flags.get(layer_name, false))
	mi.visible = enabled
	return im if enabled else null


func _commit_segments(im: ImmediateMesh, segs: Array[Array]) -> void:
	if segs.is_empty():
		return
	im.surface_begin(Mesh.PRIMITIVE_LINES)
	for seg in segs:
		var a: Vector3 = seg[0]
		var b: Vector3 = seg[1]
		var col: Color = seg[2]
		im.surface_set_color(col)
		im.surface_add_vertex(a)
		im.surface_set_color(col)
		im.surface_add_vertex(b)
	im.surface_end()


func _push_seg(segs: Array[Array], a: Vector3, b: Vector3, col: Color) -> void:
	if not _vec3_finite(a) or not _vec3_finite(b):
		return
	segs.append([a, b, col])


func _add_cross_marker(segs: Array[Array], center: Vector3, half_size: float, col: Color) -> void:
	_push_seg(segs, center + Vector3(-half_size, 0.0, 0.0), center + Vector3(half_size, 0.0, 0.0), col)
	_push_seg(segs, center + Vector3(0.0, -half_size, 0.0), center + Vector3(0.0, half_size, 0.0), col)
	_push_seg(segs, center + Vector3(0.0, 0.0, -half_size), center + Vector3(0.0, 0.0, half_size), col)


func _add_footprint_box(
	segs: Array[Array],
	ox0: float,
	ox1: float,
	oy0: float,
	oy1: float,
	z_in: float,
	surf_y: float,
	inv_self: Transform3D,
	col: Color
) -> void:
	var p00 := inv_self * ArenaBuilder.arena_in_to_world(ox0, oy0, z_in, surf_y)
	var p10 := inv_self * ArenaBuilder.arena_in_to_world(ox1, oy0, z_in, surf_y)
	var p11 := inv_self * ArenaBuilder.arena_in_to_world(ox1, oy1, z_in, surf_y)
	var p01 := inv_self * ArenaBuilder.arena_in_to_world(ox0, oy1, z_in, surf_y)
	_push_seg(segs, p00, p10, col)
	_push_seg(segs, p10, p11, col)
	_push_seg(segs, p11, p01, col)
	_push_seg(segs, p01, p00, col)


func _add_bracket_y(
	segs: Array[Array],
	cx_in: float,
	y_a: float,
	y_b: float,
	z_in: float,
	surf_y: float,
	inv_self: Transform3D,
	col: Color
) -> void:
	if y_b <= y_a + 0.05:
		return
	var cap := 1.4
	var p_a := inv_self * ArenaBuilder.arena_in_to_world(cx_in, y_a, z_in, surf_y)
	var p_b := inv_self * ArenaBuilder.arena_in_to_world(cx_in, y_b, z_in, surf_y)
	_push_seg(segs, p_a, p_b, col)
	_push_seg(
		segs,
		inv_self * ArenaBuilder.arena_in_to_world(cx_in - cap, y_a, z_in, surf_y),
		inv_self * ArenaBuilder.arena_in_to_world(cx_in + cap, y_a, z_in, surf_y),
		col
	)
	_push_seg(
		segs,
		inv_self * ArenaBuilder.arena_in_to_world(cx_in - cap, y_b, z_in, surf_y),
		inv_self * ArenaBuilder.arena_in_to_world(cx_in + cap, y_b, z_in, surf_y),
		col
	)


func _append_shape_wireframe(segs: Array[Array], shape: Shape3D, xf: Transform3D, col: Color) -> void:
	var pad := 0.0015
	if shape is BoxShape3D:
		var h := (shape as BoxShape3D).size * 0.5 + Vector3(pad, pad, pad)
		var c := [
			xf * Vector3(-h.x, -h.y, -h.z), xf * Vector3(h.x, -h.y, -h.z),
			xf * Vector3(h.x, -h.y, h.z), xf * Vector3(-h.x, -h.y, h.z),
			xf * Vector3(-h.x, h.y, -h.z), xf * Vector3(h.x, h.y, -h.z),
			xf * Vector3(h.x, h.y, h.z), xf * Vector3(-h.x, h.y, h.z),
		]
		var edges := [
			[0, 1], [1, 2], [2, 3], [3, 0],
			[4, 5], [5, 6], [6, 7], [7, 4],
			[0, 4], [1, 5], [2, 6], [3, 7],
		]
		for e in edges:
			_push_seg(segs, c[e[0]], c[e[1]], col)
	elif shape is CylinderShape3D:
		var cyl := shape as CylinderShape3D
		var r := cyl.radius + pad
		var hy := cyl.height * 0.5 + pad
		var steps := 16
		for i in range(steps):
			var a0 := TAU * float(i) / float(steps)
			var a1 := TAU * float(i + 1) / float(steps)
			var p0_b := xf * Vector3(r * cos(a0), -hy, r * sin(a0))
			var p1_b := xf * Vector3(r * cos(a1), -hy, r * sin(a1))
			var p0_t := xf * Vector3(r * cos(a0), hy, r * sin(a0))
			var p1_t := xf * Vector3(r * cos(a1), hy, r * sin(a1))
			_push_seg(segs, p0_b, p1_b, col)
			_push_seg(segs, p0_t, p1_t, col)
			if i % 4 == 0:
				_push_seg(segs, p0_b, p0_t, col)
	elif shape is SphereShape3D:
		var r := (shape as SphereShape3D).radius + pad
		var steps := 14
		for i in range(steps):
			var a0 := TAU * float(i) / float(steps)
			var a1 := TAU * float(i + 1) / float(steps)
			_push_seg(segs, xf * Vector3(r * cos(a0), 0.0, r * sin(a0)), xf * Vector3(r * cos(a1), 0.0, r * sin(a1)), col)
			_push_seg(segs, xf * Vector3(r * cos(a0), r * sin(a0), 0.0), xf * Vector3(r * cos(a1), r * sin(a1), 0.0), col)
			_push_seg(segs, xf * Vector3(0.0, r * cos(a0), r * sin(a0)), xf * Vector3(0.0, r * cos(a1), r * sin(a1)), col)
	elif shape is CapsuleShape3D:
		var cap := shape as CapsuleShape3D
		var r := cap.radius + pad
		var half_cyl := maxf(0.0, cap.height * 0.5 - cap.radius)
		var steps := 14
		for i in range(steps):
			var a0 := TAU * float(i) / float(steps)
			var a1 := TAU * float(i + 1) / float(steps)
			var p0_b := xf * Vector3(r * cos(a0), -half_cyl, r * sin(a0))
			var p1_b := xf * Vector3(r * cos(a1), -half_cyl, r * sin(a1))
			var p0_t := xf * Vector3(r * cos(a0), half_cyl, r * sin(a0))
			var p1_t := xf * Vector3(r * cos(a1), half_cyl, r * sin(a1))
			_push_seg(segs, p0_b, p1_b, col)
			_push_seg(segs, p0_t, p1_t, col)
			if i % 4 == 0:
				_push_seg(segs, p0_b, p0_t, col)


func _belongs_to_robot(cs: CollisionShape3D) -> bool:
	var cur: Node = cs
	while cur != null:
		if cur is RobotRig3D:
			return true
		cur = cur.get_parent()
	return false


func _arena_collider_color(cs: CollisionShape3D) -> Color:
	var cur: Node = cs
	while cur != null:
		if str(cur.name) == "WorkshopRoom" or str(cur.name) == "ArenaTable":
			return COLOR_COLLIDER_ROOM
		cur = cur.get_parent()
	return COLOR_COLLIDER_ARENA


func _node_world_transform(node: Node3D, stop_root: Node) -> Transform3D:
	if node.is_inside_tree():
		return node.global_transform
	var xf := Transform3D.IDENTITY
	var cur: Node = node
	while cur != null:
		if cur is Node3D:
			var n3 := cur as Node3D
			xf = n3.transform * xf
			if n3.top_level:
				break
		if cur == stop_root:
			break
		cur = cur.get_parent()
	return xf


func _resolve_pose(robot_state: Dictionary, mission_out: Dictionary) -> Vector3:
	if robot_state.has("pose_in") and robot_state["pose_in"] is Vector3:
		return robot_state["pose_in"] as Vector3
	if mission_out.has("pose_in") and mission_out["pose_in"] is Vector3:
		return mission_out["pose_in"] as Vector3
	return Vector3.ZERO


func _resolve_layout(robot_state: Dictionary) -> ArenaLayoutModel:
	if robot_state.has("layout") and robot_state["layout"] is ArenaLayoutModel:
		return robot_state["layout"] as ArenaLayoutModel
	if _layout_ref != null:
		return _layout_ref
	return null


func _resolve_warning_bounds(
	wd: Dictionary,
	item_id: String,
	layout: ArenaLayoutModel,
	world: RulesetWorld
) -> Dictionary:
	if wd.has("x0") and wd.has("x1") and wd.has("y0") and wd.has("y1"):
		return {
			"x0": float(wd["x0"]),
			"x1": float(wd["x1"]),
			"y0": float(wd["y0"]),
			"y1": float(wd["y1"]),
		}

	var primary_id := item_id.split("+")[0] if item_id.contains("+") else item_id
	if layout != null and not primary_id.is_empty():
		var item := layout.get_item(primary_id)
		if not item.is_empty():
			return ArenaLayoutModel._item_xy_bounds(item)

	if world != null and not primary_id.is_empty():
		for obs in world.obstacles:
			if str(obs.get("id", "")) == primary_id:
				var cx := float(obs.get("cx_in", 0.0))
				var cy := float(obs.get("cy_in", 0.0))
				var l := float(obs.get("length_in", 8.55))
				var w := float(obs.get("width_in", 8.2))
				return {"x0": cx - 0.5 * l, "x1": cx + 0.5 * l, "y0": cy - 0.5 * w, "y1": cy + 0.5 * w}

	return {}


static func _compute_lookahead_point(pts: PackedVector2Array, pos: Vector2, lookahead_in: float) -> Vector2:
	if pts.is_empty():
		return Vector2.ZERO
	var best_idx := 0
	var best_d2 := INF
	for i in range(pts.size()):
		var d2 := pts[i].distance_squared_to(pos)
		if d2 < best_d2:
			best_d2 = d2
			best_idx = i
	var acc := 0.0
	for i in range(best_idx, pts.size() - 1):
		var seg_len := pts[i].distance_to(pts[i + 1])
		if acc + seg_len >= lookahead_in and seg_len > 1e-6:
			var t := (lookahead_in - acc) / seg_len
			return pts[i].lerp(pts[i + 1], clampf(t, 0.0, 1.0))
		acc += seg_len
	return pts[pts.size() - 1]


static func _vec3_finite(v: Vector3) -> bool:
	return is_finite(v.x) and is_finite(v.y) and is_finite(v.z)
