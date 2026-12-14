class_name SoftContactVisualizerPanel
extends Control

## Pure Control._draw() 2D live physics cross-section & force gauge visualizer
## for the 5 MuJoCo 4.1.0 Soft-Contact Focus Benches.
## Zero extra 3D viewports, zero child nodes, MOUSE_FILTER_IGNORE.

const COL_BG := Color(0.043, 0.067, 0.102, 0.96)
const COL_PANEL := Color(0.068, 0.098, 0.145, 0.94)
const COL_BORDER := Color(0.16, 0.23, 0.32, 0.92)
const COL_GRID := Color(0.16, 0.23, 0.32, 0.45)
const COL_TEXT := Color(0.90, 0.94, 0.98, 0.96)
const COL_MUTED := Color(0.58, 0.67, 0.78, 0.90)
const COL_CYAN := Color(0.133, 0.827, 0.933, 1.0)
const COL_EMERALD := Color(0.063, 0.725, 0.506, 1.0)
const COL_AMBER := Color(0.961, 0.620, 0.043, 1.0)
const COL_RED := Color(0.937, 0.267, 0.267, 1.0)
const COL_VIOLET := Color(0.655, 0.545, 0.980, 1.0)
const COL_STEEL := Color(0.54, 0.62, 0.72, 0.95)
const COL_RUBBER := Color(0.18, 0.22, 0.28, 1.0)
const COL_TIRE_BLUE := Color(0.14, 0.56, 0.92, 0.95)

var _state: Dictionary = {}


func _init() -> void:
	name = "SoftContactVisualizerPanel"
	custom_minimum_size = Vector2(220.0, 148.0)
	size_flags_horizontal = Control.SIZE_EXPAND_FILL
	mouse_filter = Control.MOUSE_FILTER_IGNORE


func update_soft_state(sc: Dictionary) -> void:
	_state = sc.duplicate(true)
	queue_redraw()


func get_soft_state() -> Dictionary:
	return _state.duplicate(true)


func get_active_bench_id() -> String:
	return str(_state.get("bench_id", "tire_acquisition_bench"))


func is_hazard_highlighted() -> bool:
	var haz: Variant = _state.get("active_hazards", [])
	return (haz is Array and not (haz as Array).is_empty()) or bool(_state.get("hazard_triggered", false))


func _draw() -> void:
	var w := size.x
	var h := size.y
	if w < 120.0 or h < 90.0:
		return

	var hazard := is_hazard_highlighted()
	draw_rect(Rect2(Vector2.ZERO, size), COL_BG, true)
	draw_rect(Rect2(Vector2.ZERO, size), COL_RED if hazard else COL_BORDER, false, 2.0 if hazard else 1.0)

	var font := ThemeDB.fallback_font
	var bench_id := get_active_bench_id()
	var backend := str(_state.get("backend", "analytical_fallback"))
	var mj_ver := str(_state.get("mujoco_version", "4.1.0"))

	# Header strip (top 20 px)
	var hdr_h := 20.0
	draw_rect(Rect2(Vector2(1.0, 1.0), Vector2(w - 2.0, hdr_h)), COL_PANEL, true)
	draw_line(Vector2(1.0, hdr_h + 1.0), Vector2(w - 1.0, hdr_h + 1.0), COL_BORDER, 1.0)

	var short_title := "TIRE ACQUISITION"
	if bench_id == "plush_obstacle_contact_bench":
		short_title = "PLUSH CONTACT"
	elif bench_id == "drivetrain_traction_curb_bench":
		short_title = "TRACTION & CURB"
	elif bench_id == "flat_floor_tire_acquisition_bench":
		short_title = "BARE-FLOOR TIRE"
	elif bench_id == "bore_mandrel_fork_bench":
		short_title = "BORE MANDREL"

	var bk_tag := "Analytical"
	var bk_col := COL_AMBER
	if backend == "wasm_worker":
		bk_tag = "MuJoCo %s WASM" % mj_ver
		bk_col = COL_EMERALD
	elif backend == "local_sidecar":
		bk_tag = "MuJoCo Sidecar"
		bk_col = COL_CYAN

	if font != null:
		draw_string(font, Vector2(6.0, 14.0), short_title, HORIZONTAL_ALIGNMENT_LEFT, -1.0, 10, COL_TEXT)
		var pill_w := 50.0
		var pill_rect := Rect2(Vector2(w - pill_w - 5.0, 3.0), Vector2(pill_w, 14.0))
		var pill_col := COL_RED if hazard else COL_EMERALD
		draw_rect(pill_rect, Color(pill_col.r, pill_col.g, pill_col.b, 0.22), true)
		draw_rect(pill_rect, pill_col, false, 1.0)
		draw_string(font, Vector2(pill_rect.position.x + 5.0, 13.5), "HAZARD" if hazard else "SAFE", HORIZONTAL_ALIGNMENT_LEFT, pill_w - 6.0, 9, pill_col)
		var bk_x := maxf(118.0, w - pill_w - 108.0)
		draw_string(font, Vector2(bk_x, 14.0), bk_tag, HORIZONTAL_ALIGNMENT_LEFT, maxf(40.0, pill_rect.position.x - bk_x - 4.0), 9, bk_col)

	# Split body: Left 57% schematic cross-section, Right 43% live gauges vs nominal reference
	var body_top := hdr_h + 5.0
	var body_h := maxf(48.0, h - body_top - 16.0)
	var left_w := maxf(84.0, (w - 14.0) * 0.56)
	var left_rect := Rect2(Vector2(5.0, body_top), Vector2(left_w, body_h))
	var right_x := left_rect.end.x + 5.0
	var right_rect := Rect2(Vector2(right_x, body_top), Vector2(maxf(64.0, w - right_x - 5.0), body_h))

	draw_rect(left_rect, COL_PANEL, true)
	draw_rect(left_rect, COL_BORDER, false, 1.0)
	draw_rect(right_rect, COL_PANEL, true)
	draw_rect(right_rect, COL_BORDER, false, 1.0)

	if bench_id == "plush_obstacle_contact_bench":
		_draw_plush_contact_bench(left_rect, right_rect, font)
	elif bench_id == "drivetrain_traction_curb_bench":
		_draw_traction_curb_bench(left_rect, right_rect, font)
	elif bench_id == "flat_floor_tire_acquisition_bench":
		_draw_flat_floor_tire_bench(left_rect, right_rect, font)
	elif bench_id == "bore_mandrel_fork_bench":
		_draw_bore_mandrel_fork_bench(left_rect, right_rect, font)
	else:
		_draw_tire_acquisition_bench(left_rect, right_rect, font)

	# Footer status strip (bottom 14 px)
	if font != null:
		var steps := int(_state.get("step_count", 0))
		var t_s := float(_state.get("sim_time_s", 0.0))
		var c_n := float(_state.get("contact_force_n", 0.0))
		var p_n := float(_state.get("peak_force_n", 0.0))
		var foot := "t=%.2fs (%d st) | F=%.1fN Peak=%.1fN | Synthetic bench" % [t_s, steps, c_n, p_n]
		draw_string(font, Vector2(6.0, h - 4.0), foot, HORIZONTAL_ALIGNMENT_LEFT, w - 12.0, 9, COL_MUTED)


func _draw_tire_acquisition_bench(left: Rect2, right: Rect2, font: Font) -> void:
	var comp_mm := maxf(0.0, float(_state.get("compression_mm", 0.0)))
	var disp_mm := maxf(0.0, float(_state.get("displacement_mm", 0.0)))
	var peak_n := maxf(0.0, float(_state.get("peak_force_n", 0.0)))
	var contact_n := maxf(0.0, float(_state.get("contact_force_n", 0.0)))
	var tip_deg := float(_state.get("tip_deg", 0.0))
	var cmd: Dictionary = _state.get("current_cmd", {}) as Dictionary
	var nom: Dictionary = _state.get("nominal_reference", {}) as Dictionary
	var lat_mm := float(cmd.get("lateral_offset_mm", 0.0))
	var gate_stroke := float(cmd.get("gate_stroke_mm", 54.0))
	var steps := int(_state.get("step_count", 0))

	# Floor datum & pit rail markers
	var floor_y := left.end.y - 12.0
	draw_line(Vector2(left.position.x + 6.0, floor_y), Vector2(left.end.x - 6.0, floor_y), COL_STEEL, 2.0)
	var rail_w := 6.0
	var rail_h := 8.0
	draw_rect(Rect2(Vector2(left.position.x + 14.0, floor_y - rail_h), Vector2(rail_w, rail_h)), COL_AMBER, true)
	draw_rect(Rect2(Vector2(left.end.x - 20.0, floor_y - rail_h), Vector2(rail_w, rail_h)), COL_AMBER, true)

	# Lift mast & fork carriage rising by displacement_mm (0..45 mm)
	var lift_frac := clampf(disp_mm / 42.0, 0.0, 1.0)
	var mast_x := left.position.x + 12.0
	draw_rect(Rect2(Vector2(mast_x - 2.0, left.position.y + 8.0), Vector2(4.0, floor_y - left.position.y - 10.0)), COL_STEEL, true)
	var fork_y := floor_y - 6.0 - lift_frac * (left.size.y * 0.36)
	draw_rect(Rect2(Vector2(mast_x, fork_y), Vector2(left.size.x * 0.56, 4.0)), COL_CYAN, true)

	# Elastomer spare tire (squishes with compression_mm and tilts with tip_deg)
	var cx := left.position.x + left.size.x * 0.52 + clampf(lat_mm / 30.0, -1.0, 1.0) * 14.0
	var rx := 19.0 + clampf(comp_mm * 0.45, 0.0, 5.0)
	var ry := maxf(8.0, 14.0 - clampf(comp_mm * 0.7, 0.0, 5.5))
	var cy := fork_y - ry + 1.0
	_draw_tilted_ellipse(Vector2(cx, cy), rx, ry, deg_to_rad(clampf(tip_deg, -28.0, 28.0)), COL_TIRE_BLUE, COL_RUBBER)

	# Sliding 54 mm retention gate closing from right side
	var close_frac := clampf(float(steps) / 120.0, 0.12, 1.0) * clampf(gate_stroke / 54.0, 0.3, 1.25)
	var gate_x := clampf(left.end.x - 12.0 - close_frac * (left.size.x * 0.30), cx + rx - 3.0, left.end.x - 10.0)
	var gate_col := COL_RED if peak_n > 15.0 else COL_EMERALD
	draw_rect(Rect2(Vector2(gate_x, fork_y - 26.0), Vector2(5.0, 26.0)), gate_col, true)

	# Pinch force arrow when contact active
	if contact_n > 0.5:
		var arrow_len := clampf(contact_n * 1.1, 6.0, 26.0)
		var ay := cy
		draw_line(Vector2(gate_x, ay), Vector2(gate_x - arrow_len, ay), gate_col, 2.0)

	# Lateral offset reference centerline
	var center_x := left.position.x + left.size.x * 0.52
	draw_line(Vector2(center_x, left.position.y + 6.0), Vector2(center_x, floor_y), COL_GRID, 1.0)

	if font != null:
		draw_string(font, Vector2(left.position.x + 5.0, left.position.y + 12.0), "Lat %+.0fmm | Tilt %.1f°" % [lat_mm, tip_deg], HORIZONTAL_ALIGNMENT_LEFT, left.size.x - 10.0, 9, COL_MUTED)

	# Right-side metric bars
	var nom_peak := float(nom.get("peak_force_n", -1.0))
	var nom_comp := float(nom.get("compression_mm", -1.0))
	var nom_disp := float(nom.get("displacement_mm", -1.0))
	_draw_metric_bar(right, 0, "Peak Force", "%.1f N" % peak_n, peak_n, 25.0, nom_peak, 15.0, peak_n > 15.0, font)
	_draw_metric_bar(right, 1, "Elastomer Comp", "%.2f mm" % comp_mm, comp_mm, 8.0, nom_comp, 5.0, comp_mm > 5.0, font)
	_draw_metric_bar(right, 2, "Lift Height", "%.1f mm" % disp_mm, disp_mm, 45.0, nom_disp, 12.0, steps > 40 and disp_mm < 12.0, font)


func _draw_plush_contact_bench(left: Rect2, right: Rect2, font: Font) -> void:
	var comp_mm := maxf(0.0, float(_state.get("compression_mm", 0.0)))
	var disp_mm := maxf(0.0, float(_state.get("displacement_mm", 0.0)))
	var peak_n := maxf(0.0, float(_state.get("peak_force_n", 0.0)))
	var yaw_deg := float(_state.get("yaw_kick_deg", 0.0))
	var nom: Dictionary = _state.get("nominal_reference", {}) as Dictionary

	# Corridor walls top & bottom
	draw_line(Vector2(left.position.x + 4.0, left.position.y + 16.0), Vector2(left.end.x - 4.0, left.position.y + 16.0), COL_STEEL, 2.0)
	draw_line(Vector2(left.position.x + 4.0, left.end.y - 10.0), Vector2(left.end.x - 4.0, left.end.y - 10.0), COL_STEEL, 2.0)

	var mid_y := left.position.y + left.size.y * 0.54
	var push_px := clampf(disp_mm * 0.32, 0.0, left.size.x * 0.24)
	var indent_px := clampf(comp_mm * 0.45, 0.0, 9.0)

	# Robot bumper advancing from left
	var bmp_x := left.position.x + 12.0 + push_px * 0.55
	draw_rect(Rect2(Vector2(bmp_x, mid_y - 18.0), Vector2(22.0, 36.0)), Color(0.10, 0.25, 0.34, 0.95), true)
	draw_rect(Rect2(Vector2(bmp_x, mid_y - 18.0), Vector2(22.0, 36.0)), COL_CYAN, false, 1.5)

	# Compliant plush car body (compressed + displaced + yawed)
	var plush_cx := bmp_x + 22.0 + 18.0 - indent_px * 0.5 + push_px * 0.45
	var plush_w := maxf(18.0, 34.0 - indent_px)
	var plush_h := 24.0 + indent_px * 0.35
	_draw_rotated_box(Vector2(plush_cx, mid_y), Vector2(plush_w, plush_h), deg_to_rad(clampf(yaw_deg, -35.0, 35.0)), Color(0.96, 0.62, 0.04, 0.35), COL_AMBER)

	# Force vector arrow at contact interface
	if peak_n > 0.5:
		var fcol := COL_RED if peak_n > 20.0 else COL_CYAN
		var flen := clampf(peak_n * 0.85, 6.0, 26.0)
		draw_line(Vector2(bmp_x + 22.0, mid_y), Vector2(bmp_x + 22.0 + flen, mid_y), fcol, 2.0)

	if font != null:
		draw_string(font, Vector2(left.position.x + 5.0, left.position.y + 12.0), "Disp %.1fmm | Yaw %+.1f°" % [disp_mm, yaw_deg], HORIZONTAL_ALIGNMENT_LEFT, left.size.x - 10.0, 9, COL_MUTED)

	var nom_peak := float(nom.get("peak_force_n", -1.0))
	var nom_comp := float(nom.get("compression_mm", -1.0))
	var nom_disp := float(nom.get("displacement_mm", -1.0))
	_draw_metric_bar(right, 0, "Contact Peak", "%.1f N" % peak_n, peak_n, 35.0, nom_peak, 20.0, peak_n > 20.0, font)
	_draw_metric_bar(right, 1, "Plush Comp", "%.1f mm" % comp_mm, comp_mm, 25.0, nom_comp, 18.0, comp_mm > 18.0, font)
	_draw_metric_bar(right, 2, "Plush Push", "%.1f mm" % disp_mm, disp_mm, 120.0, nom_disp, -1.0, false, font)


func _draw_traction_curb_bench(left: Rect2, right: Rect2, font: Font) -> void:
	var slip := clampf(float(_state.get("slip_ratio", 0.0)), 0.0, 1.0)
	var tip_deg := absf(float(_state.get("tip_deg", 0.0)))
	var peak_n := maxf(0.0, float(_state.get("peak_force_n", 0.0)))
	var speed_ms := float(_state.get("chassis_speed_m_s", 0.0))
	var t_s := float(_state.get("sim_time_s", 0.0))
	var cmd: Dictionary = _state.get("current_cmd", {}) as Dictionary
	var nom: Dictionary = _state.get("nominal_reference", {}) as Dictionary
	var curb_mm := maxf(0.0, float(cmd.get("curb_height_mm", 0.0)))

	# Floor & raised pit-rail curb step
	var floor_y := left.end.y - 12.0
	var curb_x := left.position.x + left.size.x * 0.62
	var curb_px := clampf(curb_mm * 1.1, 0.0, 22.0)
	draw_line(Vector2(left.position.x + 6.0, floor_y), Vector2(curb_x, floor_y), COL_STEEL, 2.0)
	if curb_px > 0.5:
		draw_rect(Rect2(Vector2(curb_x, floor_y - curb_px), Vector2(left.end.x - curb_x - 6.0, curb_px)), Color(0.96, 0.62, 0.04, 0.40), true)
		draw_rect(Rect2(Vector2(curb_x, floor_y - curb_px), Vector2(left.end.x - curb_x - 6.0, curb_px)), COL_AMBER, false, 1.5)
	else:
		draw_line(Vector2(curb_x, floor_y), Vector2(left.end.x - 6.0, floor_y), COL_STEEL, 2.0)

	# 80 mm drive wheel + chassis pitch deck
	var wheel_r := 16.0
	var wheel_cx := left.position.x + left.size.x * 0.44
	var climb_y := clampf(tip_deg / 18.0, 0.0, 1.0) * curb_px * 0.65
	var wheel_c := Vector2(wheel_cx, floor_y - wheel_r - climb_y)
	var slip_col := COL_RED if slip > 0.50 else (COL_AMBER if slip > 0.25 else COL_EMERALD)

	# Pitched chassis deck bar
	var deck_ang := -deg_to_rad(clampf(tip_deg, 0.0, 30.0))
	_draw_rotated_box(wheel_c + Vector2(-10.0, -8.0), Vector2(44.0, 8.0), deck_ang, Color(0.10, 0.25, 0.34, 0.85), COL_CYAN)

	# Rubber tire + rotating spoke
	draw_circle(wheel_c, wheel_r, COL_RUBBER)
	draw_arc(wheel_c, wheel_r, 0.0, TAU, 24, slip_col, 2.2)
	draw_circle(wheel_c, 5.0, COL_STEEL)
	var spin_ang := t_s * (3.0 + absf(speed_ms) * 8.0)
	draw_line(wheel_c, wheel_c + Vector2(cos(spin_ang), sin(spin_ang)) * (wheel_r - 2.0), COL_TEXT, 1.5)

	# Slip arc glow beneath contact patch
	if slip > 0.15:
		draw_arc(wheel_c, wheel_r + 3.0, PI * 0.25, PI * 0.75, 12, slip_col, 2.0)

	if font != null:
		draw_string(font, Vector2(left.position.x + 5.0, left.position.y + 12.0), "Curb %.0fmm | v=%.2fm/s" % [curb_mm, speed_ms], HORIZONTAL_ALIGNMENT_LEFT, left.size.x - 10.0, 9, COL_MUTED)

	var nom_slip := float(nom.get("slip_ratio", -1.0))
	var nom_tip := float(nom.get("tip_deg", -1.0))
	var nom_peak := float(nom.get("peak_force_n", -1.0))
	_draw_metric_bar(right, 0, "Wheel Slip", "%.2f" % slip, slip, 1.0, nom_slip, 0.45, slip > 0.45, font)
	_draw_metric_bar(right, 1, "Pitch / Tip", "%.1f°" % tip_deg, tip_deg, 25.0, nom_tip, 12.0, tip_deg > 12.0, font)
	_draw_metric_bar(right, 2, "Peak Impact", "%.1f N" % peak_n, peak_n, 45.0, nom_peak, -1.0, false, font)


func _draw_flat_floor_tire_bench(left: Rect2, right: Rect2, font: Font) -> void:
	var comp_mm := maxf(0.0, float(_state.get("compression_mm", 0.0)))
	var disp_mm := maxf(0.0, float(_state.get("displacement_mm", 0.0)))
	var peak_n := maxf(0.0, float(_state.get("peak_force_n", 0.0)))
	var contact_n := maxf(0.0, float(_state.get("contact_force_n", 0.0)))
	var tip_deg := float(_state.get("tip_deg", 0.0))
	var haz: Variant = _state.get("active_hazards", [])
	var haz_arr: Array = haz if haz is Array else []
	var cmd: Dictionary = _state.get("current_cmd", {}) as Dictionary
	var nom: Dictionary = _state.get("nominal_reference", {}) as Dictionary
	var lat_mm := float(cmd.get("lateral_offset_mm", 0.0))
	var mu := float(cmd.get("surface_mu", 0.65))
	var curb_mm := maxf(0.0, float(cmd.get("curb_height_mm", 0.0)))
	var gate_stroke := float(cmd.get("gate_stroke_mm", 54.0))
	var steps := int(_state.get("step_count", 0))

	# Bare plywood datum line (0 mm rails - NO pit rails!)
	var floor_y := left.end.y - 12.0
	draw_line(Vector2(left.position.x + 6.0, floor_y), Vector2(left.end.x - 6.0, floor_y), COL_STEEL, 2.0)

	# Optional floor seam irregularity when testing scoop_floor_bind
	var seam_x := left.position.x + left.size.x * 0.28
	if curb_mm > 0.2:
		var seam_h := clampf(curb_mm * 1.4, 2.0, 9.0)
		var seam_col := COL_RED if haz_arr.has("mujoco_scoop_floor_bind") else COL_AMBER
		draw_rect(Rect2(Vector2(seam_x - 2.0, floor_y - seam_h), Vector2(4.0, seam_h)), seam_col, true)

	# Spring-loaded 1.5 mm tapered beveled-wedge scoop skimming bare floor
	var lift_frac := clampf(disp_mm / 42.0, 0.0, 1.0)
	var approach_frac := clampf(float(steps) / 140.0, 0.15, 1.0)
	if haz_arr.has("mujoco_scoop_floor_bind"):
		approach_frac = 0.25
	var mast_x := left.position.x + 10.0 + approach_frac * (left.size.x * 0.18)
	draw_rect(Rect2(Vector2(mast_x - 2.0, left.position.y + 10.0), Vector2(4.0, floor_y - left.position.y - 12.0)), COL_STEEL, true)

	var scoop_y := floor_y - 1.5 - lift_frac * (left.size.y * 0.34)
	var tray_w := left.size.x * 0.36
	var wedge_w := 14.0
	var wedge_pts := PackedVector2Array([
		Vector2(mast_x, scoop_y - 4.0),
		Vector2(mast_x + tray_w, scoop_y - 4.0),
		Vector2(mast_x + tray_w + wedge_w, scoop_y),
		Vector2(mast_x, scoop_y),
	])
	draw_colored_polygon(wedge_pts, COL_CYAN)
	# Rear backstop on scoop carriage
	draw_rect(Rect2(Vector2(mast_x, scoop_y - 22.0), Vector2(4.0, 22.0)), COL_CYAN, true)

	# Hollow annulus spare tire cross-section (OD 68.18 mm / ID 40.30 mm / H 27.60 mm)
	var pushed := haz_arr.has("mujoco_tire_push_away")
	var push_px := 22.0 if pushed else 0.0
	var tire_cx := left.position.x + left.size.x * 0.56 + push_px + clampf(lat_mm / 35.0, -1.0, 1.0) * 10.0
	var outer_half_w := 24.0 + clampf(comp_mm * 0.35, 0.0, 4.0)
	var inner_half_w := 13.5
	var tire_h := maxf(10.0, 18.0 - clampf(comp_mm * 0.65, 0.0, 5.0))
	var tire_base_y := floor_y if pushed else (scoop_y - 3.5)
	var tire_cy := tire_base_y - tire_h * 0.5
	var ang := deg_to_rad(clampf(tip_deg, -24.0, 24.0))
	var wall_w := maxf(5.0, outer_half_w - inner_half_w)
	var wall_offset := (outer_half_w + inner_half_w) * 0.5
	_draw_rotated_box(Vector2(tire_cx - wall_offset * cos(ang), tire_cy - wall_offset * sin(ang)), Vector2(wall_w, tire_h), ang, COL_TIRE_BLUE, COL_RUBBER)
	_draw_rotated_box(Vector2(tire_cx + wall_offset * cos(ang), tire_cy + wall_offset * sin(ang)), Vector2(wall_w, tire_h), ang, COL_TIRE_BLUE, COL_RUBBER)

	# Retention gate + bore engagement mandrel descending into hollow bore
	var close_frac := clampf(float(steps) / 220.0, 0.08, 1.0) * clampf(gate_stroke / 54.0, 0.3, 1.2)
	var gate_col := COL_RED if (haz_arr.has("mujoco_gate_pinch_jam") or peak_n > 15.0) else COL_EMERALD
	var bore_pin_x := tire_cx if not pushed else (mast_x + tray_w - 6.0)
	var bore_pin_y := scoop_y - 26.0 + close_frac * 18.0
	draw_rect(Rect2(Vector2(bore_pin_x - 3.0, bore_pin_y), Vector2(6.0, 14.0)), gate_col, true)
	var front_gate_x := clampf(left.end.x - 10.0 - close_frac * (left.size.x * 0.14), bore_pin_x + 14.0, left.end.x - 8.0)
	draw_rect(Rect2(Vector2(front_gate_x, bore_pin_y - 4.0), Vector2(4.0, 20.0)), gate_col, true)
	draw_line(Vector2(bore_pin_x, bore_pin_y), Vector2(front_gate_x + 2.0, bore_pin_y - 4.0), gate_col, 2.0)

	if contact_n > 0.5:
		var arrow_len := clampf(contact_n * 1.1, 6.0, 22.0)
		draw_line(Vector2(front_gate_x, tire_cy), Vector2(front_gate_x - arrow_len, tire_cy), gate_col, 2.0)

	if font != null:
		draw_string(font, Vector2(left.position.x + 5.0, left.position.y + 12.0), "0mm Bare Floor | mu=%.2f | Lat %+.0fmm" % [mu, lat_mm], HORIZONTAL_ALIGNMENT_LEFT, left.size.x - 10.0, 9, COL_MUTED)

	var nom_peak := float(nom.get("peak_force_n", -1.0))
	var nom_comp := float(nom.get("compression_mm", -1.0))
	var nom_disp := float(nom.get("displacement_mm", -1.0))
	_draw_metric_bar(right, 0, "Peak Force", "%.1f N" % peak_n, peak_n, 25.0, nom_peak, 15.0, peak_n > 15.0, font)
	_draw_metric_bar(right, 1, "Elastomer Comp", "%.2f mm" % comp_mm, comp_mm, 8.0, nom_comp, 5.0, comp_mm > 5.0, font)
	_draw_metric_bar(right, 2, "Lift Height", "%.1f mm" % disp_mm, disp_mm, 45.0, nom_disp, 12.0, steps > 240 and disp_mm < 12.0, font)


func _draw_bore_mandrel_fork_bench(left: Rect2, right: Rect2, font: Font) -> void:
	var comp_mm := maxf(0.0, float(_state.get("compression_mm", 0.0)))
	var disp_mm := maxf(0.0, float(_state.get("displacement_mm", 0.0)))
	var peak_n := maxf(0.0, float(_state.get("peak_force_n", 0.0)))
	var tip_deg := float(_state.get("tip_deg", 0.0))
	var haz: Variant = _state.get("active_hazards", [])
	var haz_arr: Array = haz if haz is Array else []
	var cmd: Dictionary = _state.get("current_cmd", {}) as Dictionary
	var nom: Dictionary = _state.get("nominal_reference", {}) as Dictionary
	var lat_mm := float(cmd.get("lateral_offset_mm", 0.0))
	var gate_f := float(cmd.get("gate_force_n", 6.0))
	var steps := int(_state.get("step_count", 0))

	# Bare plywood datum line (0 mm rails - NO pit rails)
	var floor_y := left.end.y - 12.0
	draw_line(Vector2(left.position.x + 6.0, floor_y), Vector2(left.end.x - 6.0, floor_y), COL_STEEL, 2.0)

	# Hollow annulus spare tire cross-section resting on bare floor or lifted by radial shoes
	var missed := haz_arr.has("mujoco_mandrel_bore_miss")
	var dropped := haz_arr.has("mujoco_tire_drop")
	var lift_frac := clampf(disp_mm / 78.0, 0.0, 1.0)
	var tire_cx := left.position.x + left.size.x * 0.54
	var outer_half_w := 24.0 + clampf(comp_mm * 0.35, 0.0, 4.0)
	var inner_half_w := 13.5
	var tire_h := maxf(10.0, 18.0 - clampf(comp_mm * 0.45, 0.0, 4.0))
	var tire_base_y := floor_y if (missed or dropped) else (floor_y - lift_frac * (left.size.y * 0.36))
	var tire_cy := tire_base_y - tire_h * 0.5
	var ang := deg_to_rad(clampf(tip_deg, -24.0, 24.0))
	var wall_w := maxf(5.0, outer_half_w - inner_half_w)
	var wall_offset := (outer_half_w + inner_half_w) * 0.5
	_draw_rotated_box(Vector2(tire_cx - wall_offset * cos(ang), tire_cy - wall_offset * sin(ang)), Vector2(wall_w, tire_h), ang, COL_TIRE_BLUE, COL_RUBBER)
	_draw_rotated_box(Vector2(tire_cx + wall_offset * cos(ang), tire_cy + wall_offset * sin(ang)), Vector2(wall_w, tire_h), ang, COL_TIRE_BLUE, COL_RUBBER)

	# Overhead mandrel collar + pin + radial bore-catch shoes
	var pin_cx := tire_cx + clampf(lat_mm / 26.0, -1.0, 1.0) * 20.0
	var ins_frac := clampf(float(steps) / 120.0, 0.0, 1.0)
	var car_lift_px := (left.size.y * 0.36 * lift_frac) if not dropped else (left.size.y * 0.32 * clampf(float(steps - 180) / 180.0, 0.0, 1.0))
	var collar_y := (left.position.y + 18.0) + (0.0 if missed else ins_frac * 24.0) - car_lift_px
	collar_y = clampf(collar_y, left.position.y + 14.0, floor_y - 26.0)
	var arm_x0 := left.position.x + 10.0
	draw_rect(Rect2(Vector2(arm_x0, collar_y - 4.0), Vector2(maxf(8.0, pin_cx - arm_x0 + 6.0), 4.0)), COL_CYAN, true)
	draw_rect(Rect2(Vector2(pin_cx - 18.0, collar_y), Vector2(36.0, 4.0)), COL_CYAN, true)
	var pin_col := COL_RED if missed else COL_AMBER
	draw_rect(Rect2(Vector2(pin_cx - 6.0, collar_y + 4.0), Vector2(12.0, 18.0)), pin_col, true)
	# Radial expanding elastomer shoes inside the hollow bore
	var shoe_expand := clampf(gate_f / 10.0, 0.1, 1.0) * 6.0 if steps >= 125 else 0.0
	var shoe_col := COL_RED if haz_arr.has("mujoco_shoe_overclamp_jam") else COL_EMERALD
	draw_rect(Rect2(Vector2(pin_cx - 9.0 - shoe_expand, collar_y + 10.0), Vector2(4.0, 8.0)), shoe_col, true)
	draw_rect(Rect2(Vector2(pin_cx + 5.0 + shoe_expand, collar_y + 10.0), Vector2(4.0, 8.0)), shoe_col, true)

	if font != null:
		draw_string(font, Vector2(left.position.x + 5.0, left.position.y + 12.0), "0mm Mandrel | Clamp %.1fN | Lat %+.0fmm" % [gate_f, lat_mm], HORIZONTAL_ALIGNMENT_LEFT, left.size.x - 10.0, 9, COL_MUTED)

	var nom_peak := float(nom.get("peak_force_n", -1.0))
	var nom_comp := float(nom.get("compression_mm", -1.0))
	var nom_disp := float(nom.get("displacement_mm", -1.0))
	_draw_metric_bar(right, 0, "Peak Force", "%.1f N" % peak_n, peak_n, 45.0, nom_peak, 18.0, peak_n > 18.0, font)
	_draw_metric_bar(right, 1, "Bore Comp", "%.2f mm" % comp_mm, comp_mm, 8.0, nom_comp, 5.0, comp_mm > 5.0, font)
	_draw_metric_bar(right, 2, "Lift Height", "%.1f mm" % disp_mm, disp_mm, 85.0, nom_disp, 12.0, steps > 250 and disp_mm < 12.0, font)


func _draw_metric_bar(
	area: Rect2,
	slot_idx: int,
	label: String,
	val_str: String,
	val: float,
	max_val: float,
	nom_val: float,
	limit_val: float,
	is_alert: bool,
	font: Font
) -> void:
	var pad := 5.0
	var slot_h := (area.size.y - 2.0 * pad) / 3.0
	var y0 := area.position.y + pad + float(slot_idx) * slot_h
	var bar_w := maxf(24.0, area.size.x - 2.0 * pad)
	var x0 := area.position.x + pad

	if font != null:
		draw_string(font, Vector2(x0, y0 + 9.0), label, HORIZONTAL_ALIGNMENT_LEFT, bar_w * 0.62, 9, COL_MUTED)
		draw_string(font, Vector2(x0 + bar_w * 0.52, y0 + 9.0), val_str, HORIZONTAL_ALIGNMENT_RIGHT, bar_w * 0.48, 9, COL_RED if is_alert else COL_TEXT)

	var bar_rect := Rect2(Vector2(x0, y0 + 13.0), Vector2(bar_w, maxf(6.0, slot_h - 19.0)))
	draw_rect(bar_rect, Color(0.03, 0.05, 0.08, 0.95), true)
	draw_rect(bar_rect, COL_BORDER, false, 1.0)

	var frac := clampf(val / maxf(1e-6, max_val), 0.0, 1.0)
	var fill_col := COL_RED if is_alert else (COL_AMBER if frac > 0.72 else COL_CYAN)
	if frac > 0.005:
		draw_rect(Rect2(bar_rect.position + Vector2(1.0, 1.0), Vector2((bar_rect.size.x - 2.0) * frac, maxf(2.0, bar_rect.size.y - 2.0))), fill_col, true)

	# Nominal MuJoCo 4.1.0 reference tick (violet)
	if nom_val >= 0.0:
		var nx := bar_rect.position.x + bar_rect.size.x * clampf(nom_val / maxf(1e-6, max_val), 0.0, 1.0)
		draw_line(Vector2(nx, bar_rect.position.y - 1.5), Vector2(nx, bar_rect.end.y + 1.5), COL_VIOLET, 1.6)

	# Hazard threshold tick (red)
	if limit_val > 0.0:
		var lx := bar_rect.position.x + bar_rect.size.x * clampf(limit_val / maxf(1e-6, max_val), 0.0, 1.0)
		draw_line(Vector2(lx, bar_rect.position.y - 1.0), Vector2(lx, bar_rect.end.y + 1.0), COL_RED, 1.2)


func _draw_tilted_ellipse(center: Vector2, rx: float, ry: float, ang: float, fill: Color, rim: Color) -> void:
	var pts := PackedVector2Array()
	var c := cos(ang)
	var s := sin(ang)
	for i in range(24):
		var a := TAU * float(i) / 24.0
		var lx := rx * cos(a)
		var ly := ry * sin(a)
		pts.append(center + Vector2(lx * c - ly * s, lx * s + ly * c))
	draw_colored_polygon(pts, fill)
	var closed := pts.duplicate()
	closed.append(pts[0])
	draw_polyline(closed, rim, 2.0)


func _draw_rotated_box(center: Vector2, sz: Vector2, ang: float, fill: Color, stroke: Color) -> void:
	var hw := sz.x * 0.5
	var hh := sz.y * 0.5
	var c := cos(ang)
	var s := sin(ang)
	var corners: Array[Vector2] = [
		Vector2(-hw, -hh),
		Vector2(hw, -hh),
		Vector2(hw, hh),
		Vector2(-hw, hh),
	]
	var pts := PackedVector2Array()
	for v in corners:
		pts.append(center + Vector2(v.x * c - v.y * s, v.x * s + v.y * c))
	draw_colored_polygon(pts, fill)
	var closed := pts.duplicate()
	closed.append(pts[0])
	draw_polyline(closed, stroke, 1.6)
