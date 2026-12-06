class_name BuildModeController
extends Node3D

signal active_changed(active: bool)
signal placement_kind_changed(kind: String)
signal selection_changed(item_id: String, item: Dictionary)
signal layout_changed(warnings: Array[Dictionary])

const DEFAULT_ROTATION_SNAP_DEG := 15.0
const MAX_UNDO_STEPS := 32

var _active: bool = false
var _selected_kind: String = "plush_guide"
var _selected_id: String = ""
var _snap_rotation: bool = false
var _snap_deg: float = DEFAULT_ROTATION_SNAP_DEG
var _dragging: bool = false
var _drag_undo_pushed: bool = false
var _undo_stack: Array[Dictionary] = []
var _redo_stack: Array[Dictionary] = []

var _arena: ArenaBuilder = null
var _layout: ArenaLayoutModel = null
var _world: RulesetWorld = null
var _cfg: RobotConfig = null
var _movable_plush: bool = true
var _physical_tires: bool = true
var _cached_warnings: Array[Dictionary] = []

var _selection_mesh_inst: MeshInstance3D = null
var _selection_mesh: ImmediateMesh = null
var _selection_mat: StandardMaterial3D = null


func _init() -> void:
	name = "BuildModeController"
	_selection_mesh = ImmediateMesh.new()
	_selection_mat = StandardMaterial3D.new()
	_selection_mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
	_selection_mat.albedo_color = Color(0.20, 0.90, 1.0, 0.95)
	_selection_mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
	_selection_mat.vertex_color_use_as_albedo = false

	_selection_mesh_inst = MeshInstance3D.new()
	_selection_mesh_inst.name = "BuildSelectionGizmo"
	_selection_mesh_inst.mesh = _selection_mesh
	_selection_mesh_inst.material_override = _selection_mat
	_selection_mesh_inst.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	_selection_mesh_inst.visible = false
	add_child(_selection_mesh_inst)


func bind(
	arena: ArenaBuilder,
	layout: ArenaLayoutModel,
	world: RulesetWorld,
	cfg: RobotConfig,
	movable_plush: bool = true,
	physical_tires: bool = true
) -> void:
	_arena = arena
	_layout = layout
	_world = world
	_cfg = cfg
	_movable_plush = movable_plush
	_physical_tires = physical_tires
	if _layout != null and not _selected_id.is_empty():
		if _layout.get_item(_selected_id).is_empty():
			_selected_id = ""
	_recompute_warnings()
	_refresh_selection_gizmo()


func set_arena_builder(arena: ArenaBuilder) -> void:
	_arena = arena
	_refresh_selection_gizmo()


func set_layout_model(layout: ArenaLayoutModel) -> void:
	_layout = layout
	if _layout == null or _layout.get_item(_selected_id).is_empty():
		_selected_id = ""
	_recompute_warnings()
	_refresh_selection_gizmo()


func set_world(world: RulesetWorld) -> void:
	_world = world


func set_robot_config(cfg: RobotConfig) -> void:
	_cfg = cfg
	_recompute_warnings()


func set_sim_options(movable_plush: bool, physical_tires: bool) -> void:
	_movable_plush = movable_plush
	_physical_tires = physical_tires


func set_active(enabled: bool) -> void:
	if _active == enabled:
		return
	_active = enabled
	if not _active:
		_dragging = false
	_refresh_selection_gizmo()
	active_changed.emit(_active)


func is_active() -> bool:
	return _active


func set_selected_kind(kind: String) -> void:
	var clean := kind.strip_edges()
	if not (clean in ArenaLayoutModel.VALID_KINDS):
		return
	if _selected_kind != clean:
		_selected_kind = clean
		placement_kind_changed.emit(_selected_kind)


func get_selected_kind() -> String:
	return _selected_kind


func set_rotation_snap(enabled: bool, step_deg: float = DEFAULT_ROTATION_SNAP_DEG) -> void:
	_snap_rotation = enabled
	if is_finite(step_deg) and step_deg > 0.0:
		_snap_deg = step_deg


func is_rotation_snap_enabled() -> bool:
	return _snap_rotation


func get_selected_id() -> String:
	return _selected_id


func get_selected_item() -> Dictionary:
	if _layout == null or _selected_id.is_empty():
		return {}
	return _layout.get_item(_selected_id)


func select_item(item_id: String) -> bool:
	if item_id.is_empty() or _layout == null:
		_selected_id = ""
		_refresh_selection_gizmo()
		selection_changed.emit("", {})
		return false
	var item := _layout.get_item(item_id)
	if item.is_empty():
		return false
	_selected_id = item_id
	_refresh_selection_gizmo()
	selection_changed.emit(_selected_id, item)
	return true


func select_next_item(step: int = 1) -> Dictionary:
	if _layout == null:
		return {"ok": false, "id": "", "item": {}, "total": 0}
	var items := _layout.get_items()
	var n := items.size()
	if n == 0:
		select_item("")
		return {"ok": false, "id": "", "item": {}, "total": 0}
	var cur_idx := -1
	if not _selected_id.is_empty():
		for i in range(n):
			if str(items[i].get("id", "")) == _selected_id:
				cur_idx = i
				break
	var dir := -1 if step < 0 else 1
	var next_idx := 0
	if cur_idx < 0:
		next_idx = (n - 1) if dir < 0 else 0
	else:
		next_idx = posmod(cur_idx + dir, n)
	var next_id := str(items[next_idx].get("id", ""))
	select_item(next_id)
	return {
		"ok": not next_id.is_empty(),
		"id": next_id,
		"item": get_selected_item(),
		"index": next_idx,
		"total": n,
	}


func select_at_arena_in(pos_in: Vector2, pick_pad_in: float = 1.5) -> Dictionary:
	if _layout == null or not _vec2_finite(pos_in):
		select_item("")
		return {}
	var best_id := ""
	var best_dist := INF
	for it in _layout.get_items():
		var kind := str(it.get("kind", ""))
		var cx := float(it.get("cx_in", 0.0))
		var cy := float(it.get("cy_in", 0.0))
		var dist := pos_in.distance_to(Vector2(cx, cy))
		var hit := false
		if kind == "human_disc":
			var r := float(it.get("radius_in", 5.0)) + pick_pad_in
			hit = dist <= r
		else:
			var yaw := float(it.get("yaw_rad", 0.0))
			var hl := 0.5 * float(it.get("length_in", 8.0)) + pick_pad_in
			var hw := 0.5 * float(it.get("width_in", 8.0)) + pick_pad_in
			var d := pos_in - Vector2(cx, cy)
			var c := cos(-yaw)
			var s := sin(-yaw)
			var lx := c * d.x - s * d.y
			var ly := s * d.x + c * d.y
			hit = absf(lx) <= hl and absf(ly) <= hw
		if hit and dist < best_dist:
			best_dist = dist
			best_id = str(it.get("id", ""))
	if best_id.is_empty():
		select_item("")
		return {}
	select_item(best_id)
	return get_selected_item()


func place_at_arena_in(pos_in: Vector2, yaw_deg: float = 0.0) -> Dictionary:
	if not _vec2_finite(pos_in) or not is_finite(yaw_deg):
		return {"ok": false, "id": "", "item": {}, "error": "Position and yaw must be finite"}
	_ensure_layout()
	push_undo_snapshot()

	var clamped := _clamp_to_board(pos_in)
	var eff_yaw := snappedf(yaw_deg, _snap_deg) if _snap_rotation else yaw_deg
	var res := _layout.add_item({
		"kind": _selected_kind,
		"cx_in": clamped.x,
		"cy_in": clamped.y,
		"yaw_rad": deg_to_rad(eff_yaw),
	})
	if not bool(res.get("ok", false)):
		_pop_undo_snapshot()
		return res

	_selected_id = str(res.get("id", ""))
	_apply_layout_change()
	selection_changed.emit(_selected_id, get_selected_item())
	return res


func move_selected(pos_in: Vector2) -> Dictionary:
	if _layout == null or _selected_id.is_empty():
		return {"ok": false, "error": "No item selected"}
	if not _vec2_finite(pos_in):
		return {"ok": false, "error": "Position must be finite"}
	var pushed := false
	if _dragging:
		if not _drag_undo_pushed:
			push_undo_snapshot()
			_drag_undo_pushed = true
			pushed = true
	else:
		push_undo_snapshot()
		pushed = true
	var clamped := _clamp_to_board(pos_in)
	var res := _layout.update_item(_selected_id, {
		"cx_in": clamped.x,
		"cy_in": clamped.y,
	})
	if bool(res.get("ok", false)):
		_apply_layout_change()
	elif pushed:
		_pop_undo_snapshot()
		if _dragging:
			_drag_undo_pushed = false
	return res


func rotate_selected(delta_deg: float, snap_override: Variant = null) -> Dictionary:
	if _layout == null or _selected_id.is_empty():
		return {"ok": false, "error": "No item selected"}
	if not is_finite(delta_deg):
		return {"ok": false, "error": "Rotation delta must be finite"}
	var cur := _layout.get_item(_selected_id)
	if cur.is_empty():
		return {"ok": false, "error": "Selected item not found"}
	push_undo_snapshot()
	var next_deg := rad_to_deg(float(cur.get("yaw_rad", 0.0))) + delta_deg
	var use_snap := bool(snap_override) if snap_override != null else _snap_rotation
	if use_snap:
		next_deg = snappedf(next_deg, _snap_deg)
	var res := _layout.update_item(_selected_id, {"yaw_rad": deg_to_rad(next_deg)})
	if bool(res.get("ok", false)):
		_apply_layout_change()
	else:
		_pop_undo_snapshot()
	return res


func resize_selected(size_in: Vector2) -> Dictionary:
	if _layout == null or _selected_id.is_empty():
		return {"ok": false, "error": "No item selected"}
	if not _vec2_finite(size_in) or size_in.x <= 0.0 or size_in.y <= 0.0:
		return {"ok": false, "error": "Size dimensions must be finite and > 0"}
	var cur := _layout.get_item(_selected_id)
	if cur.is_empty():
		return {"ok": false, "error": "Selected item not found"}
	push_undo_snapshot()

	var patch := {
		"length_in": size_in.x,
		"width_in": size_in.y,
	}
	if str(cur.get("kind", "")) == "human_disc":
		var r_in := 0.5 * maxf(size_in.x, size_in.y)
		patch["radius_in"] = r_in
		patch["length_in"] = 2.0 * r_in
		patch["width_in"] = 2.0 * r_in

	var res := _layout.update_item(_selected_id, patch)
	if bool(res.get("ok", false)):
		_apply_layout_change()
	else:
		_pop_undo_snapshot()
	return res


func resize_all_plush(size_in: Vector2) -> Dictionary:
	if _layout == null:
		return {"ok": false, "error": "Layout model unavailable"}
	if not _vec2_finite(size_in) or size_in.x < 1.0 or size_in.y < 1.0 or size_in.x > 36.0 or size_in.y > 36.0:
		return {"ok": false, "error": "Caliper L/W must be finite and within [1.0, 36.0] in"}
	var targets := _layout.get_plush_obstacles()
	if targets.is_empty():
		return {"ok": false, "error": "No plush obstacles on arena"}
	push_undo_snapshot()
	var updated := 0
	for obs in targets:
		var oid := str(obs.get("id", ""))
		if oid.is_empty():
			continue
		var r := _layout.update_item(oid, {"length_in": size_in.x, "width_in": size_in.y})
		if bool(r.get("ok", false)):
			updated += 1
	if updated > 0:
		_apply_layout_change()
		return {"ok": true, "updated_count": updated, "length_in": size_in.x, "width_in": size_in.y}
	_pop_undo_snapshot()
	return {"ok": false, "error": "Failed to resize plush obstacles"}


func nudge_selected(delta_in: Vector2) -> Dictionary:
	if _layout == null or _selected_id.is_empty():
		return {"ok": false, "error": "No item selected"}
	if not _vec2_finite(delta_in):
		return {"ok": false, "error": "Nudge delta must be finite"}
	var cur := _layout.get_item(_selected_id)
	if cur.is_empty():
		return {"ok": false, "error": "Selected item not found"}
	var next_pos := Vector2(float(cur.get("cx_in", 0.0)) + delta_in.x, float(cur.get("cy_in", 0.0)) + delta_in.y)
	return move_selected(next_pos)


func duplicate_selected(offset_in: Vector2 = Vector2(2.0, 0.0)) -> Dictionary:
	if _layout == null or _selected_id.is_empty():
		return {"ok": false, "id": "", "item": {}, "error": "No item selected"}
	if not _vec2_finite(offset_in):
		return {"ok": false, "id": "", "item": {}, "error": "Offset must be finite"}
	var cur := _layout.get_item(_selected_id)
	if cur.is_empty():
		return {"ok": false, "id": "", "item": {}, "error": "Selected item not found"}
	push_undo_snapshot()
	var cloned := cur.duplicate(true)
	cloned.erase("id")
	var clamped := _clamp_to_board(Vector2(float(cur.get("cx_in", 0.0)) + offset_in.x, float(cur.get("cy_in", 0.0)) + offset_in.y))
	cloned["cx_in"] = clamped.x
	cloned["cy_in"] = clamped.y
	var res := _layout.add_item(cloned)
	if not bool(res.get("ok", false)):
		_pop_undo_snapshot()
		return res
	_selected_id = str(res.get("id", ""))
	_apply_layout_change()
	selection_changed.emit(_selected_id, get_selected_item())
	return res


func delete_selected() -> bool:
	if _layout == null or _selected_id.is_empty():
		return false
	push_undo_snapshot()
	var removed := _layout.remove_item(_selected_id)
	if not removed:
		_pop_undo_snapshot()
		return false
	_selected_id = ""
	_dragging = false
	_drag_undo_pushed = false
	_apply_layout_change()
	selection_changed.emit("", {})
	return true


func push_undo_snapshot(clear_redo: bool = true) -> void:
	if _layout == null:
		return
	if clear_redo:
		_redo_stack.clear()
	_undo_stack.append({
		"layout": _layout.snapshot_items(),
		"selected_id": _selected_id,
	})
	while _undo_stack.size() > MAX_UNDO_STEPS:
		_undo_stack.remove_at(0)


func _pop_undo_snapshot() -> void:
	if not _undo_stack.is_empty():
		_undo_stack.remove_at(_undo_stack.size() - 1)


func clear_undo_history() -> void:
	_undo_stack.clear()
	_redo_stack.clear()
	_drag_undo_pushed = false


func get_undo_count() -> int:
	return _undo_stack.size()


func get_redo_count() -> int:
	return _redo_stack.size()


func undo_last_edit() -> Dictionary:
	if _layout == null or _undo_stack.is_empty():
		return {"ok": false, "error": "Nothing to undo", "undo_count": 0, "redo_count": _redo_stack.size()}
	_redo_stack.append({
		"layout": _layout.snapshot_items(),
		"selected_id": _selected_id,
	})
	while _redo_stack.size() > MAX_UNDO_STEPS:
		_redo_stack.remove_at(0)
	var snap: Dictionary = _undo_stack[_undo_stack.size() - 1]
	_undo_stack.remove_at(_undo_stack.size() - 1)
	_layout.restore_items_snapshot(snap.get("layout", {}) as Dictionary)
	var prev_sel := str(snap.get("selected_id", ""))
	_selected_id = prev_sel if (not prev_sel.is_empty() and not _layout.get_item(prev_sel).is_empty()) else ""
	_dragging = false
	_drag_undo_pushed = false
	_apply_layout_change()
	selection_changed.emit(_selected_id, get_selected_item())
	return {
		"ok": true,
		"undo_count": _undo_stack.size(),
		"redo_count": _redo_stack.size(),
		"item_count": _layout.get_items().size(),
		"selected_id": _selected_id,
	}


func redo_last_edit() -> Dictionary:
	if _layout == null or _redo_stack.is_empty():
		return {"ok": false, "error": "Nothing to redo", "undo_count": _undo_stack.size(), "redo_count": 0}
	push_undo_snapshot(false)
	var snap: Dictionary = _redo_stack[_redo_stack.size() - 1]
	_redo_stack.remove_at(_redo_stack.size() - 1)
	_layout.restore_items_snapshot(snap.get("layout", {}) as Dictionary)
	var next_sel := str(snap.get("selected_id", ""))
	_selected_id = next_sel if (not next_sel.is_empty() and not _layout.get_item(next_sel).is_empty()) else ""
	_dragging = false
	_drag_undo_pushed = false
	_apply_layout_change()
	selection_changed.emit(_selected_id, get_selected_item())
	return {
		"ok": true,
		"undo_count": _undo_stack.size(),
		"redo_count": _redo_stack.size(),
		"item_count": _layout.get_items().size(),
		"selected_id": _selected_id,
	}


func get_clearance_warnings() -> Array[Dictionary]:
	_recompute_warnings()
	var copy: Array[Dictionary] = []
	for w in _cached_warnings:
		copy.append(w.duplicate(true))
	return copy


func ray_to_arena_in(camera: Camera3D, screen_pos: Vector2) -> Variant:
	if camera == null or not is_instance_valid(camera) or not _vec2_finite(screen_pos):
		return null
	var surf_y := _arena.get_arena_surface_y() if _arena != null else ArenaBuilder.ARENA_SURFACE_Y
	var origin := camera.project_ray_origin(screen_pos)
	var dir := camera.project_ray_normal(screen_pos)
	var plane := Plane(Vector3.UP, surf_y)
	var hit: Variant = plane.intersects_ray(origin, dir)
	if hit == null or not (hit is Vector3):
		return null
	var hit_world := hit as Vector3
	if not (is_finite(hit_world.x) and is_finite(hit_world.y) and is_finite(hit_world.z)):
		return null
	var arena_pt := ArenaBuilder.world_to_arena_in(hit_world, surf_y)
	return Vector2(arena_pt.x, arena_pt.y)


func is_on_arena_board(pos_in: Vector2) -> bool:
	return (
		_vec2_finite(pos_in)
		and pos_in.x >= 0.0 and pos_in.x <= ArenaBuilder.BOARD_LENGTH_IN
		and pos_in.y >= 0.0 and pos_in.y <= ArenaBuilder.BOARD_WIDTH_IN
	)


func handle_pointer_press(camera: Camera3D, screen_pos: Vector2) -> Dictionary:
	if not _active:
		return {"handled": false}
	var hit: Variant = ray_to_arena_in(camera, screen_pos)
	if hit == null or not (hit is Vector2):
		return {"handled": false}
	var pos_in := hit as Vector2
	var existing := select_at_arena_in(pos_in)
	if not existing.is_empty():
		_dragging = true
		_drag_undo_pushed = false
		return {"handled": true, "action": "select", "item": existing}
	if is_on_arena_board(pos_in):
		var placed := place_at_arena_in(pos_in, 0.0)
		if bool(placed.get("ok", false)):
			_dragging = true
			_drag_undo_pushed = true
			return {"handled": true, "action": "place", "item": placed.get("item", {})}
	return {"handled": false}


func handle_pointer_drag(camera: Camera3D, screen_pos: Vector2) -> bool:
	if not _active or not _dragging or _selected_id.is_empty():
		return false
	var hit: Variant = ray_to_arena_in(camera, screen_pos)
	if hit == null or not (hit is Vector2):
		return false
	var res := move_selected(hit as Vector2)
	return bool(res.get("ok", false))


func handle_pointer_release() -> void:
	_dragging = false
	_drag_undo_pushed = false


func _ensure_layout() -> void:
	if _layout == null:
		_layout = ArenaLayoutModel.new()


func _apply_layout_change() -> void:
	if _arena != null and is_instance_valid(_arena):
		_arena.rebuild_arena(_world, _layout, _movable_plush, _physical_tires)
	_recompute_warnings()
	_refresh_selection_gizmo()
	layout_changed.emit(get_clearance_warnings())


func _recompute_warnings() -> void:
	if _layout == null:
		_cached_warnings.clear()
		return
	_cached_warnings = _layout.corridor_clearance_warnings(_cfg)


func _refresh_selection_gizmo() -> void:
	if _selection_mesh == null or _selection_mesh_inst == null:
		return
	_selection_mesh.clear_surfaces()
	if not _active or _layout == null or _selected_id.is_empty():
		_selection_mesh_inst.visible = false
		return
	var item := _layout.get_item(_selected_id)
	if item.is_empty():
		_selection_mesh_inst.visible = false
		return

	var surf_y := _arena.get_arena_surface_y() if _arena != null else ArenaBuilder.ARENA_SURFACE_Y
	var inv_self := global_transform.affine_inverse() if is_inside_tree() else Transform3D.IDENTITY
	var kind := str(item.get("kind", ""))
	var cx := float(item.get("cx_in", 0.0))
	var cy := float(item.get("cy_in", 0.0))
	var z_in := 0.35

	_selection_mesh.surface_begin(Mesh.PRIMITIVE_LINES)
	if kind == "human_disc":
		var r := float(item.get("radius_in", 5.0)) + 0.6
		var segs := 24
		for i in range(segs):
			var a0 := TAU * float(i) / float(segs)
			var a1 := TAU * float(i + 1) / float(segs)
			var p0 := inv_self * ArenaBuilder.arena_in_to_world(cx + r * cos(a0), cy + r * sin(a0), z_in, surf_y)
			var p1 := inv_self * ArenaBuilder.arena_in_to_world(cx + r * cos(a1), cy + r * sin(a1), z_in, surf_y)
			_selection_mesh.surface_add_vertex(p0)
			_selection_mesh.surface_add_vertex(p1)
	else:
		var yaw := float(item.get("yaw_rad", 0.0))
		var len_in := float(item.get("length_in", 8.55)) + 0.8
		var wid_in := float(item.get("width_in", 8.2)) + 0.8
		var pts := RulesetWorld.obstacle_footprint(len_in, wid_in, cx, cy, yaw)
		for i in range(pts.size()):
			var a := pts[i]
			var b := pts[(i + 1) % pts.size()]
			_selection_mesh.surface_add_vertex(inv_self * ArenaBuilder.arena_in_to_world(a.x, a.y, z_in, surf_y))
			_selection_mesh.surface_add_vertex(inv_self * ArenaBuilder.arena_in_to_world(b.x, b.y, z_in, surf_y))
	_selection_mesh.surface_end()
	_selection_mesh_inst.visible = true


static func _clamp_to_board(pos_in: Vector2) -> Vector2:
	return Vector2(
		clampf(pos_in.x, 0.0, ArenaBuilder.BOARD_LENGTH_IN),
		clampf(pos_in.y, 0.0, ArenaBuilder.BOARD_WIDTH_IN)
	)


static func _vec2_finite(v: Vector2) -> bool:
	return is_finite(v.x) and is_finite(v.y)
