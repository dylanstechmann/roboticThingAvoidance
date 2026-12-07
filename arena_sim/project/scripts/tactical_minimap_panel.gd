class_name TacticalMinimapPanel
extends Control

## Pure Control._draw() 2D top-down tactical radar of the 96 x 48 in arena.
## Zero extra 3D viewports, zero child nodes, MOUSE_FILTER_IGNORE.
## Displays arena walls, pit boxes #1-#3 (cyan target -> emerald parked),
## Start Box, white oval band, center divider, live plush cars / human discs,
## online VehicleMap sensed clusters, planned route, driven trail, contact pins,
## robot footprint + heading arrow, and EKF ghost marker.

const ARENA_W_IN := 96.0
const ARENA_H_IN := 48.0

const COL_BG := Color(0.043, 0.067, 0.102, 0.96)
const COL_TRACK := Color(0.082, 0.114, 0.165, 0.96)
const COL_PIT_FLOOR := Color(0.058, 0.082, 0.122, 0.96)
const COL_WALL := Color(0.68, 0.74, 0.82, 0.95)
const COL_PIT_WALL := Color(0.32, 0.39, 0.48, 0.90)
const COL_WHITE_BAND := Color(0.92, 0.95, 0.98, 0.38)
const COL_BOX_IDLE := Color(0.75, 0.82, 0.90, 0.22)
const COL_BOX_TARGET := Color(0.133, 0.827, 0.933, 0.85)
const COL_BOX_PARKED := Color(0.063, 0.725, 0.506, 0.90)
const COL_START_BOX := Color(0.063, 0.725, 0.506, 0.60)
const COL_PLAN := Color(0.133, 0.827, 0.933, 0.52)
const COL_TRAIL := Color(0.063, 0.725, 0.506, 0.78)
const COL_PLUSH := Color(0.961, 0.620, 0.043, 0.92)
const COL_HUMAN := Color(0.937, 0.267, 0.267, 0.85)
const COL_SENSED := Color(0.92, 0.28, 0.86, 0.92)
const COL_ROBOT := Color(0.133, 0.827, 0.933, 1.0)
const COL_EKF := Color(0.655, 0.545, 0.980, 0.90)
const COL_REF_GHOST := Color(1.0, 0.74, 0.16, 0.88)
const COL_PIN_WALL := Color(0.961, 0.620, 0.043, 0.95)
const COL_PIN_VEH := Color(0.937, 0.267, 0.267, 0.95)

var _state: Dictionary = {}


func _init() -> void:
	name = "TacticalMinimapPanel"
	custom_minimum_size = Vector2(236.0, 120.0)
	size_flags_horizontal = Control.SIZE_EXPAND_FILL
	size_flags_vertical = Control.SIZE_EXPAND_FILL
	mouse_filter = Control.MOUSE_FILTER_IGNORE


func update_minimap(data: Dictionary) -> void:
	_state = data
	queue_redraw()


func get_minimap_state() -> Dictionary:
	return _state.duplicate(true)


func _arena_to_px(ax: float, ay: float, rect: Rect2) -> Vector2:
	var u := clampf(ax / ARENA_W_IN, 0.0, 1.0)
	var v := 1.0 - clampf(ay / ARENA_H_IN, 0.0, 1.0)
	return Vector2(rect.position.x + u * rect.size.x, rect.position.y + v * rect.size.y)


func _draw() -> void:
	var w := size.x
	var h := size.y
	if w < 48.0 or h < 28.0:
		return

	draw_rect(Rect2(Vector2.ZERO, size), COL_BG, true)
	var pad := 4.0
	var avail_w := maxf(20.0, w - 2.0 * pad)
	var avail_h := maxf(10.0, h - 2.0 * pad)
	var scale := minf(avail_w / ARENA_W_IN, avail_h / ARENA_H_IN)
	var map_w := ARENA_W_IN * scale
	var map_h := ARENA_H_IN * scale
	var map_rect := Rect2(
		Vector2(0.5 * (w - map_w), 0.5 * (h - map_h)),
		Vector2(map_w, map_h)
	)

	# Track & pit backgrounds
	draw_rect(map_rect, COL_TRACK, true)
	var pit_rect := Rect2(
		_arena_to_px(0.0, 48.0, map_rect),
		Vector2(28.0 * scale, 48.0 * scale)
	)
	draw_rect(pit_rect, COL_PIT_FLOOR, true)

	# White oval track ring
	var ring_pts := PackedVector2Array()
	for pt in SensorSuite.DEFAULT_OUTER_RING:
		ring_pts.append(_arena_to_px(float(pt[0]), float(pt[1]), map_rect))
	if ring_pts.size() >= 3:
		ring_pts.append(ring_pts[0])
		draw_polyline(ring_pts, COL_WHITE_BAND, 1.2, true)

	# Start/finish checkered line x=34
	var sf0 := _arena_to_px(34.0, 1.0, map_rect)
	var sf1 := _arena_to_px(34.0, 15.0, map_rect)
	draw_line(sf0, sf1, Color(0.95, 0.97, 1.0, 0.72), 1.5, true)

	# Pit Boxes #1 (y=1..15), #2 (y=17..31), #3 (y=33..47) & Start Box (x=13..27, y=33..47)
	var assigned_box := int(_state.get("assigned_box", 1))
	var parked := bool(_state.get("parked", false))
	var pit_ys: Array[Vector2] = [Vector2(1.0, 15.0), Vector2(17.0, 31.0), Vector2(33.0, 47.0)]
	for bi in range(3):
		var y0 := pit_ys[bi].x
		var y1 := pit_ys[bi].y
		var tl := _arena_to_px(1.0, y1, map_rect)
		var br := _arena_to_px(13.0, y0, map_rect)
		var brect := Rect2(tl, br - tl)
		var is_target := (bi + 1) == assigned_box
		var fill_c := COL_BOX_IDLE
		if is_target:
			fill_c = Color(COL_BOX_PARKED.r, COL_BOX_PARKED.g, COL_BOX_PARKED.b, 0.28) if parked else Color(COL_BOX_TARGET.r, COL_BOX_TARGET.g, COL_BOX_TARGET.b, 0.24)
		draw_rect(brect, fill_c, true)
		draw_rect(brect, (COL_BOX_PARKED if parked else COL_BOX_TARGET) if is_target else Color(0.55, 0.65, 0.75, 0.45), false, 1.6 if is_target else 1.0)

	var st_tl := _arena_to_px(13.0, 47.0, map_rect)
	var st_br := _arena_to_px(27.0, 33.0, map_rect)
	draw_rect(Rect2(st_tl, st_br - st_tl), Color(0.063, 0.725, 0.506, 0.14), true)
	draw_rect(Rect2(st_tl, st_br - st_tl), COL_START_BOX, false, 1.0)

	# Arena walls: pit perimeter (dark) + gray racecourse perimeter & center divider
	draw_rect(map_rect, COL_PIT_WALL, false, 1.5)
	var gray_x := _arena_to_px(28.0, 48.0, map_rect).x
	draw_line(Vector2(gray_x, map_rect.position.y), Vector2(map_rect.end.x, map_rect.position.y), COL_WALL, 2.0, true)
	draw_line(Vector2(gray_x, map_rect.end.y), Vector2(map_rect.end.x, map_rect.end.y), COL_WALL, 2.0, true)
	draw_line(Vector2(map_rect.end.x, map_rect.position.y), Vector2(map_rect.end.x, map_rect.end.y), COL_WALL, 2.0, true)
	# Pit lane separator (x=28, y=15..33)
	draw_line(_arena_to_px(28.0, 15.0, map_rect), _arena_to_px(28.0, 33.0, map_rect), COL_WALL, 2.0, true)
	# Center divider (x=44..80, y=24)
	draw_line(_arena_to_px(44.0, 24.0, map_rect), _arena_to_px(80.0, 24.0, map_rect), COL_WALL, 2.2, true)

	# Planned path polyline
	var plan_raw: Variant = _state.get("planned_path", [])
	if plan_raw is Array and (plan_raw as Array).size() >= 2:
		var p_pts := PackedVector2Array()
		for item in (plan_raw as Array):
			if item is Array and (item as Array).size() >= 2:
				p_pts.append(_arena_to_px(float(item[0]), float(item[1]), map_rect))
		if p_pts.size() >= 2:
			draw_polyline(p_pts, COL_PLAN, 1.2, true)

	# Driven trail polyline
	var trail_raw: Variant = _state.get("driven_trail", [])
	if trail_raw is Array and (trail_raw as Array).size() >= 2:
		var t_pts := PackedVector2Array()
		for item in (trail_raw as Array):
			if item is Array and (item as Array).size() >= 2:
				t_pts.append(_arena_to_px(float(item[0]), float(item[1]), map_rect))
		if t_pts.size() >= 2:
			draw_polyline(t_pts, COL_TRAIL, 1.5, true)

	# Wave 73: EKF-estimated ghost trail polyline (violet) when EKF ghost or replay active
	var ekf_trail_raw: Variant = _state.get("ekf_trail", [])
	if ekf_trail_raw is Array and (ekf_trail_raw as Array).size() >= 2:
		var e_pts := PackedVector2Array()
		for item in (ekf_trail_raw as Array):
			if item is Array and (item as Array).size() >= 2:
				e_pts.append(_arena_to_px(float(item[0]), float(item[1]), map_rect))
		if e_pts.size() >= 2:
			draw_polyline(e_pts, Color(COL_EKF.r, COL_EKF.g, COL_EKF.b, 0.72), 1.2, true)

	# Wave 78: Pinned reference ghost comparison trail & synchronized ghost marker (gold)
	var ref_trail_raw: Variant = _state.get("reference_ghost_trail", [])
	if ref_trail_raw is Array and (ref_trail_raw as Array).size() >= 2:
		var r_pts := PackedVector2Array()
		for item in (ref_trail_raw as Array):
			if item is Array and (item as Array).size() >= 2:
				r_pts.append(_arena_to_px(float(item[0]), float(item[1]), map_rect))
		if r_pts.size() >= 2:
			draw_polyline(r_pts, COL_REF_GHOST, 1.5, true)
	var ref_pose_raw: Variant = _state.get("reference_ghost_pose", [])
	if ref_pose_raw is Array and (ref_pose_raw as Array).size() >= 2:
		var rgc := _arena_to_px(float((ref_pose_raw as Array)[0]), float((ref_pose_raw as Array)[1]), map_rect)
		var rg_rad_in := clampf(float(_state.get("reference_ghost_radius_in", 4.25)), 2.0, 8.0)
		draw_arc(rgc, maxf(3.5, rg_rad_in * scale), 0.0, TAU, 16, COL_REF_GHOST, 1.4, true)

	# Live plush obstacles
	var obs_raw: Variant = _state.get("obstacles", [])
	if obs_raw is Array:
		for o in (obs_raw as Array):
			if not (o is Dictionary):
				continue
			var od: Dictionary = o as Dictionary
			var oc := _arena_to_px(float(od.get("x", 0.0)), float(od.get("y", 0.0)), map_rect)
			var ow := maxf(3.0, float(od.get("l", 5.0)) * scale)
			var oh := maxf(3.0, float(od.get("w", 4.2)) * scale)
			draw_rect(Rect2(oc - Vector2(0.5 * ow, 0.5 * oh), Vector2(ow, oh)), COL_PLUSH, true)

	# Human safety discs
	var hum_raw: Variant = _state.get("human_discs", [])
	if hum_raw is Array:
		for hd in (hum_raw as Array):
			if not (hd is Dictionary):
				continue
			var hdict: Dictionary = hd as Dictionary
			var hc := _arena_to_px(float(hdict.get("x", 0.0)), float(hdict.get("y", 0.0)), map_rect)
			var hr := maxf(3.0, float(hdict.get("r", 5.0)) * scale)
			draw_circle(hc, hr, Color(COL_HUMAN.r, COL_HUMAN.g, COL_HUMAN.b, 0.35))
			draw_arc(hc, hr, 0.0, TAU, 16, COL_HUMAN, 1.3, true)

	# Online sensed VehicleMap clusters (magenta outlines)
	var sv_raw: Variant = _state.get("sensed_vehicles", [])
	if sv_raw is Array:
		for sv in (sv_raw as Array):
			if not (sv is Dictionary):
				continue
			var svd: Dictionary = sv as Dictionary
			var sc := _arena_to_px(float(svd.get("x", 0.0)), float(svd.get("y", 0.0)), map_rect)
			var sw := maxf(4.0, float(svd.get("l", 5.0)) * scale)
			var sh := maxf(4.0, float(svd.get("w", 4.2)) * scale)
			draw_rect(Rect2(sc - Vector2(0.5 * sw, 0.5 * sh), Vector2(sw, sh)), COL_SENSED, false, 1.5)

	# Contact pins
	var pins_raw: Variant = _state.get("contact_pins", [])
	if pins_raw is Array:
		for pin in (pins_raw as Array):
			if not (pin is Dictionary):
				continue
			var pd: Dictionary = pin as Dictionary
			var pc := _arena_to_px(float(pd.get("x", 0.0)), float(pd.get("y", 0.0)), map_rect)
			var pcol := COL_PIN_WALL if str(pd.get("kind", "")) == "wall" else COL_PIN_VEH
			draw_circle(pc, 2.2, pcol)

	# EKF ghost marker when diverging > 0.3 in
	var rp_raw: Variant = _state.get("robot_pose", [0.0, 0.0, 0.0])
	var ep_raw: Variant = _state.get("ekf_pose", rp_raw)
	if rp_raw is Array and (rp_raw as Array).size() >= 3:
		var rx := float(rp_raw[0])
		var ry := float(rp_raw[1])
		var ryaw := float(rp_raw[2])
		if ep_raw is Array and (ep_raw as Array).size() >= 2:
			var ex := float(ep_raw[0])
			var ey := float(ep_raw[1])
			if Vector2(rx - ex, ry - ey).length() >= 0.3:
				var ec := _arena_to_px(ex, ey, map_rect)
				draw_arc(ec, maxf(3.0, 4.0 * scale), 0.0, TAU, 14, COL_EKF, 1.2, true)

		var rc := _arena_to_px(rx, ry, map_rect)
		var r_w := float(_state.get("chassis_w_in", 10.0)) * scale
		var r_l := float(_state.get("chassis_l_in", 10.0)) * scale
		var is_round := str(_state.get("chassis_shape", "square")) == "round"
		if is_round:
			var rr := maxf(3.5, 0.5 * r_w)
			draw_circle(rc, rr, Color(COL_ROBOT.r, COL_ROBOT.g, COL_ROBOT.b, 0.32))
			draw_arc(rc, rr, 0.0, TAU, 18, COL_ROBOT, 1.8, true)
		else:
			var hx := 0.5 * r_l
			var hy := 0.5 * r_w
			var ca := cos(-ryaw)
			var sa := sin(-ryaw)
			var corners := PackedVector2Array([
				rc + Vector2(hx * ca - hy * sa, hx * sa + hy * ca),
				rc + Vector2(-hx * ca - hy * sa, -hx * sa + hy * ca),
				rc + Vector2(-hx * ca + hy * sa, -hx * sa - hy * ca),
				rc + Vector2(hx * ca + hy * sa, hx * sa - hy * ca),
			])
			draw_colored_polygon(corners, Color(COL_ROBOT.r, COL_ROBOT.g, COL_ROBOT.b, 0.32))
			corners.append(corners[0])
			draw_polyline(corners, COL_ROBOT, 1.6, true)

		# Forward heading arrow
		var fwd := Vector2(cos(ryaw), -sin(ryaw))
		var tip := rc + fwd * maxf(6.5, 0.65 * r_l)
		draw_line(rc, tip, Color(1.0, 1.0, 1.0, 0.95), 1.8, true)
		draw_circle(tip, 1.6, Color(1.0, 1.0, 1.0, 0.95))
