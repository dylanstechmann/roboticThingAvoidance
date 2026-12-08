class_name FpvReticleOverlay
extends Control

## 2D tactical FPV reticle overlay drawn purely via Control._draw() (zero child nodes, zero orphan leaks).
## Renders 90 deg FOV corner brackets, horizon ticks, bearing-projected emerald AprilTag lock-on box,
## and start-flag status pill over both PiP FPV and full-screen Onboard FPV camera views.

const COL_HUD := Color(0.22, 0.82, 0.98, 0.72)
const COL_HUD_FAINT := Color(0.22, 0.82, 0.98, 0.34)
const COL_TAG := Color(0.16, 0.96, 0.56, 0.96)
const COL_TAG_FILL := Color(0.05, 0.28, 0.18, 0.32)
const COL_FLAG_UP := Color(0.16, 0.94, 0.52, 0.95)
const COL_FLAG_DOWN := Color(0.98, 0.68, 0.14, 0.95)
const COL_WARN_RED := Color(0.98, 0.32, 0.32, 0.95)
const COL_TOF_VEH := Color(0.96, 0.28, 0.56, 0.92)
const COL_TOF_MUTED := Color(0.55, 0.64, 0.74, 0.45)
const COL_PILL_BG := Color(0.04, 0.07, 0.12, 0.82)

var compact: bool = false
var _camera_read: Dictionary = {}
var _sim_time_s: float = 0.0
var _speed_in_s: float = 0.0
var _tof_hits: Array = []
var _attitude_rad: Vector2 = Vector2.ZERO


func _init() -> void:
	name = "FpvReticleOverlay"
	mouse_filter = Control.MOUSE_FILTER_IGNORE
	set_anchors_preset(Control.PRESET_FULL_RECT)


func update_reticle(
	camera_read: Dictionary,
	sim_time_s: float = 0.0,
	speed_in_s: float = 0.0,
	tof_hits: Array = [],
	attitude_rad: Vector2 = Vector2.ZERO
) -> void:
	_camera_read = camera_read.duplicate(true)
	_sim_time_s = sim_time_s if is_finite(sim_time_s) else 0.0
	_speed_in_s = speed_in_s if is_finite(speed_in_s) else 0.0
	if not tof_hits.is_empty():
		_tof_hits = tof_hits.duplicate(true)
	elif camera_read.get("tof_hits", []) is Array:
		_tof_hits = (camera_read.get("tof_hits", []) as Array).duplicate(true)
	else:
		_tof_hits = []
	var p_rad := attitude_rad.x if is_finite(attitude_rad.x) and absf(attitude_rad.x) > 1e-6 else float(camera_read.get("pitch_rad", 0.0))
	var r_rad := attitude_rad.y if is_finite(attitude_rad.y) and absf(attitude_rad.y) > 1e-6 else float(camera_read.get("roll_rad", 0.0))
	_attitude_rad = Vector2(
		p_rad if is_finite(p_rad) else 0.0,
		r_rad if is_finite(r_rad) else 0.0
	)
	queue_redraw()


func _active_status_pill() -> Dictionary:
	if bool(_camera_read.get("motion_blur_dropped", false)):
		return {"text": "BLUR DROP", "color": COL_WARN_RED}
	if bool(_camera_read.get("motion_blur_active", false)):
		return {"text": "MOTION BLUR", "color": COL_FLAG_DOWN}
	if bool(_camera_read.get("tag_occluded", false)):
		var rsn := str(_camera_read.get("tag_occlusion_reason", "")).to_upper()
		var txt := "TAG OCCLUDED" if (compact or rsn.is_empty()) else ("TAG OCCLUDED · %s" % rsn)
		return {"text": txt, "color": COL_FLAG_DOWN}
	if bool(_camera_read.get("tag_foreshortened_lost", false)):
		return {"text": "OBLIQUE <0.25", "color": COL_FLAG_DOWN}
	if bool(_camera_read.get("flag_occluded", false)):
		return {"text": "FLAG OCCLUDED", "color": COL_FLAG_DOWN}
	return {"text": "", "color": COL_HUD}


func get_reticle_state() -> Dictionary:
	var cos_inc := clampf(float(_camera_read.get("tag_cos_incidence", 1.0)), 0.0, 1.0)
	var pill := _active_status_pill()
	return {
		"compact": compact,
		"tag_visible": bool(_camera_read.get("tag_visible", false)),
		"tag_id": int(_camera_read.get("tag_id", 0)),
		"tag_range_in": float(_camera_read.get("tag_range_in", -1.0)),
		"tag_cos_incidence": cos_inc,
		"tag_occluded": bool(_camera_read.get("tag_occluded", false)),
		"flag_visible": bool(_camera_read.get("flag_visible", false)),
		"flag_up": bool(_camera_read.get("flag_up", false)),
		"flag_occluded": bool(_camera_read.get("flag_occluded", false)),
		"motion_blur_active": bool(_camera_read.get("motion_blur_active", false)),
		"motion_blur_dropped": bool(_camera_read.get("motion_blur_dropped", false)),
		"tof_bar_count": mini(5, _tof_hits.size()),
		"pitch_rad": _attitude_rad.x,
		"roll_rad": _attitude_rad.y,
		"status_pill": str(pill.get("text", "")),
	}


func _draw() -> void:
	var w := size.x
	var h := size.y
	if w < 60.0 or h < 40.0:
		return

	var pad := 8.0 if compact else 28.0
	var top_pad := 8.0 if compact else 64.0
	var bot_pad := 8.0 if compact else 48.0
	var brk := 10.0 if compact else 22.0
	var lw := 1.4 if compact else 2.0

	var x0 := pad
	var x1 := w - pad
	var y0 := top_pad
	var y1 := h - bot_pad
	if x1 <= x0 + 20.0 or y1 <= y0 + 20.0:
		return

	# Corner FOV frame brackets
	_draw_corner(Vector2(x0, y0), Vector2(1.0, 1.0), brk, COL_HUD, lw)
	_draw_corner(Vector2(x1, y0), Vector2(-1.0, 1.0), brk, COL_HUD, lw)
	_draw_corner(Vector2(x0, y1), Vector2(1.0, -1.0), brk, COL_HUD, lw)
	_draw_corner(Vector2(x1, y1), Vector2(-1.0, -1.0), brk, COL_HUD, lw)

	# Horizon center ticks (with pitch/roll attitude) & aiming pip
	var cx := 0.5 * w
	var cy := 0.5 * (y0 + y1)
	var tick_gap := 12.0 if compact else 28.0
	var tick_len := 14.0 if compact else 34.0
	var pitch_px := clampf(_attitude_rad.x * (35.0 if compact else 80.0), -0.25 * (y1 - y0), 0.25 * (y1 - y0))
	var roll_ang := -_attitude_rad.y
	var h_right := Vector2(cos(roll_ang), sin(roll_ang))
	var h_down := Vector2(-h_right.y, h_right.x)
	var h_ctr := Vector2(cx, cy) + h_down * pitch_px
	draw_line(h_ctr - h_right * (tick_gap + tick_len), h_ctr - h_right * tick_gap, COL_HUD_FAINT, 1.2)
	draw_line(h_ctr + h_right * tick_gap, h_ctr + h_right * (tick_gap + tick_len), COL_HUD_FAINT, 1.2)
	# Pitch +/-10 deg ladder ticks & roll index
	var ladder_dy := 10.0 if compact else 22.0
	var ladder_w := 6.0 if compact else 14.0
	for sgn_v in [-1.0, 1.0]:
		var sgn := float(sgn_v)
		var lc := h_ctr + h_down * (sgn * ladder_dy)
		draw_line(lc - h_right * (0.65 * tick_gap + ladder_w), lc - h_right * (0.65 * tick_gap), COL_HUD_FAINT, 1.0)
		draw_line(lc + h_right * (0.65 * tick_gap), lc + h_right * (0.65 * tick_gap + ladder_w), COL_HUD_FAINT, 1.0)
	draw_line(Vector2(cx, cy - 4.0), Vector2(cx, cy + 4.0), COL_HUD_FAINT, 1.2)
	draw_circle(Vector2(cx, cy), 1.8 if compact else 2.4, COL_HUD)

	var font := ThemeDB.fallback_font
	var fsize := 9 if compact else 12

	# Bottom-left FOV & speed readout
	if font != null:
		var fov_txt := "90deg FPV · %.1f in/s" % absf(_speed_in_s) if not compact else "90deg FPV"
		draw_string(font, Vector2(x0 + 4.0, y1 - 4.0), fov_txt, HORIZONTAL_ALIGNMENT_LEFT, -1, fsize, COL_HUD)

	# 5-ray ToF range bars (bottom-right inside FOV frame)
	if not _tof_hits.is_empty():
		var sorted_hits: Array[Dictionary] = []
		for item in _tof_hits:
			if item is Dictionary:
				sorted_hits.append(item as Dictionary)
		sorted_hits.sort_custom(func(a: Dictionary, b: Dictionary) -> bool:
			return float(a.get("angle_local_rad", 0.0)) > float(b.get("angle_local_rad", 0.0))
		)
		var bar_count := mini(5, sorted_hits.size())
		if bar_count > 0:
			var bar_w := 6.0 if compact else 11.0
			var bar_gap := 2.0 if compact else 4.0
			var max_bh := 22.0 if compact else 44.0
			var tot_w := float(bar_count) * bar_w + float(bar_count - 1) * bar_gap
			var bx0 := x1 - tot_w - (4.0 if compact else 8.0)
			var by_base := y1 - (4.0 if compact else 6.0)
			for bi in range(bar_count):
				var src_idx := int(floor(float(bi) * float(sorted_hits.size()) / float(bar_count))) if sorted_hits.size() > 5 else bi
				var hit: Dictionary = sorted_hits[src_idx]
				var bx := bx0 + float(bi) * (bar_w + bar_gap)
				draw_rect(Rect2(bx, by_base - max_bh, bar_w, max_bh), Color(0.04, 0.08, 0.14, 0.55), true)
				draw_rect(Rect2(bx, by_base - max_bh, bar_w, max_bh), COL_HUD_FAINT, false, 1.0)
				var dropped := bool(hit.get("dropped", false))
				var rng_in := float(hit.get("range_in", -1.0))
				if not dropped and rng_in >= 0.0:
					var frac := clampf(rng_in / 40.0, 0.08, 1.0)
					var bh := max_bh * frac
					var bcol := COL_TOF_VEH if bool(hit.get("is_vehicle", false)) else COL_HUD
					draw_rect(Rect2(bx + 1.0, by_base - bh, maxf(2.0, bar_w - 2.0), bh), bcol, true)
				else:
					draw_line(Vector2(bx + 1.0, by_base - 2.0), Vector2(bx + bar_w - 1.0, by_base - 2.0), COL_TOF_MUTED, 1.5)

	# True 3D pitch/roll pinhole perspective projection for AprilTag lock-on reticle
	# Camera uses 90 deg horizontal FOV (KEEP_WIDTH: tan(hfov/2)=1.0, tan(vfov/2)=h/w)
	# mounted at sensor_height_in (default 4.5 in); overhead AprilTag sits at ~9.055 in (0.23 m).
	var tag_vis := bool(_camera_read.get("tag_visible", false))
	if tag_vis:
		var tid := int(_camera_read.get("tag_id", 0))
		var trng := maxf(1.0, float(_camera_read.get("tag_range_in", 12.0)))
		var tbearing := float(_camera_read.get("tag_bearing_rad", 0.0))
		var cos_inc := clampf(float(_camera_read.get("tag_cos_incidence", 1.0)), 0.10, 1.0)
		var tag_col := COL_TAG if cos_inc >= 0.25 else COL_FLAG_DOWN
		var tag_fill := COL_TAG_FILL if cos_inc >= 0.25 else Color(0.28, 0.18, 0.04, 0.32)

		var cam_z_in := float(_camera_read.get("cam_height_in", 4.5))
		var tag_z_in := float(_camera_read.get("tag_height_in", 9.055))
		var dz_in := tag_z_in - cam_z_in
		var x_fwd := trng * cos(tbearing)
		var y_left := trng * sin(tbearing)
		var pitch_r := _attitude_rad.x
		var roll_r := _attitude_rad.y
		var cp := cos(pitch_r)
		var sp := sin(pitch_r)
		var z_cam := maxf(0.5, x_fwd * cp + dz_in * sp)
		var up_p := -x_fwd * sp + dz_in * cp
		var cr := cos(roll_r)
		var sr := sin(roll_r)
		var cam_right := -y_left * cr - up_p * sr
		var cam_up := -y_left * sr + up_p * cr
		var tan_hfov_half := 1.0 # 90 deg horizontal FOV
		var tan_vfov_half := maxf(0.25, (h / maxf(1.0, w)) * tan_hfov_half)
		var ndc_x := cam_right / (z_cam * tan_hfov_half)
		var ndc_y := -cam_up / (z_cam * tan_vfov_half)
		var raw_cx := 0.5 * w + ndc_x * (0.5 * w)
		var raw_cy := 0.5 * h + ndc_y * (0.5 * h)
		var tag_half_in := 1.48 # 75 mm / 2 physical AprilTag board half-size
		var persp_hh := (tag_half_in / (z_cam * tan_vfov_half)) * (0.5 * h)
		var b_half_h := clampf(persp_hh, 10.0 if compact else 18.0, 22.0 if compact else 56.0)
		var b_half_w := maxf(4.0 if compact else 8.0, b_half_h * cos_inc)
		var box_cx := clampf(raw_cx, x0 + b_half_w + 6.0, x1 - b_half_w - 6.0)
		var box_cy := clampf(raw_cy, y0 + b_half_h + (18.0 if not compact else 14.0), y1 - b_half_h - 10.0)
		var brect := Rect2(box_cx - b_half_w, box_cy - b_half_h, 2.0 * b_half_w, 2.0 * b_half_h)
		draw_rect(brect, tag_fill, true)
		var c_len := minf(5.0 if compact else 10.0, b_half_w * 0.85)
		_draw_corner(brect.position, Vector2(1.0, 1.0), c_len, tag_col, lw)
		_draw_corner(Vector2(brect.end.x, brect.position.y), Vector2(-1.0, 1.0), c_len, tag_col, lw)
		_draw_corner(Vector2(brect.position.x, brect.end.y), Vector2(1.0, -1.0), c_len, tag_col, lw)
		_draw_corner(brect.end, Vector2(-1.0, -1.0), c_len, tag_col, lw)
		if font != null:
			var tag_lbl := "TAG #%d · %.1f\"" % [tid, maxf(0.0, trng)]
			if not compact and cos_inc < 0.95:
				tag_lbl += " · %.0f%%" % (cos_inc * 100.0)
			var lbl_w := float(tag_lbl.length()) * (5.8 if compact else 7.4) + 10.0
			var lbl_h := 14.0 if compact else 18.0
			var lx := clampf(box_cx - 0.5 * lbl_w, x0 + 2.0, x1 - lbl_w - 2.0)
			var ly := brect.position.y - lbl_h - 3.0
			if ly < y0 + 2.0:
				ly = minf(y1 - lbl_h - 2.0, brect.end.y + 3.0)
			draw_rect(Rect2(lx, ly, lbl_w, lbl_h), COL_PILL_BG, true)
			draw_rect(Rect2(lx, ly, lbl_w, lbl_h), tag_col, false, 1.0)
			draw_string(font, Vector2(lx + 4.0, ly + lbl_h - 3.5), tag_lbl, HORIZONTAL_ALIGNMENT_LEFT, -1, fsize, tag_col)

	# Occlusion / motion-blur status pill (top-left inside FOV frame)
	var status_pill := _active_status_pill()
	var pill_txt := str(status_pill.get("text", ""))
	if not pill_txt.is_empty() and font != null:
		var s_col: Color = status_pill.get("color", COL_FLAG_DOWN)
		var sp_w := float(pill_txt.length()) * (5.6 if compact else 7.2) + 12.0
		var sp_h := 14.0 if compact else 19.0
		var spx := x0 + 4.0
		var spy := y0 + 4.0
		draw_rect(Rect2(spx, spy, sp_w, sp_h), COL_PILL_BG, true)
		draw_rect(Rect2(spx, spy, sp_w, sp_h), s_col, false, 1.2)
		draw_string(font, Vector2(spx + 5.0, spy + sp_h - 4.0), pill_txt, HORIZONTAL_ALIGNMENT_LEFT, -1, fsize, s_col)

	# Start Flag status pill (top-right inside FOV frame)
	if bool(_camera_read.get("flag_visible", false)) and font != null:
		var f_up := bool(_camera_read.get("flag_up", false))
		var f_col := COL_FLAG_UP if f_up else COL_FLAG_DOWN
		var f_txt := "FLAG UP · GO" if f_up else "FLAG DOWN · WAIT"
		var pill_w := float(f_txt.length()) * (5.6 if compact else 7.2) + 12.0
		var pill_h := 14.0 if compact else 19.0
		var px := maxf(x0 + 4.0, x1 - pill_w - 4.0)
		var py := y0 + 4.0
		draw_rect(Rect2(px, py, pill_w, pill_h), COL_PILL_BG, true)
		draw_rect(Rect2(px, py, pill_w, pill_h), f_col, false, 1.2)
		draw_string(font, Vector2(px + 5.0, py + pill_h - 4.0), f_txt, HORIZONTAL_ALIGNMENT_LEFT, -1, fsize, f_col)


func _draw_corner(pt: Vector2, dir: Vector2, length: float, col: Color, width: float) -> void:
	draw_line(pt, pt + Vector2(dir.x * length, 0.0), col, width)
	draw_line(pt, pt + Vector2(0.0, dir.y * length), col, width)
