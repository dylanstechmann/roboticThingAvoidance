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
const COL_PILL_BG := Color(0.04, 0.07, 0.12, 0.82)

var compact: bool = false
var _camera_read: Dictionary = {}
var _sim_time_s: float = 0.0
var _speed_in_s: float = 0.0


func _init() -> void:
	name = "FpvReticleOverlay"
	mouse_filter = Control.MOUSE_FILTER_IGNORE
	set_anchors_preset(Control.PRESET_FULL_RECT)


func update_reticle(camera_read: Dictionary, sim_time_s: float = 0.0, speed_in_s: float = 0.0) -> void:
	_camera_read = camera_read.duplicate(true)
	_sim_time_s = sim_time_s if is_finite(sim_time_s) else 0.0
	_speed_in_s = speed_in_s if is_finite(speed_in_s) else 0.0
	queue_redraw()


func get_reticle_state() -> Dictionary:
	return {
		"compact": compact,
		"tag_visible": bool(_camera_read.get("tag_visible", false)),
		"tag_id": int(_camera_read.get("tag_id", 0)),
		"tag_range_in": float(_camera_read.get("tag_range_in", -1.0)),
		"flag_visible": bool(_camera_read.get("flag_visible", false)),
		"flag_up": bool(_camera_read.get("flag_up", false)),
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

	# Horizon center ticks & aiming pip
	var cx := 0.5 * w
	var cy := 0.5 * (y0 + y1)
	var tick_gap := 12.0 if compact else 28.0
	var tick_len := 14.0 if compact else 34.0
	draw_line(Vector2(cx - tick_gap - tick_len, cy), Vector2(cx - tick_gap, cy), COL_HUD_FAINT, 1.2)
	draw_line(Vector2(cx + tick_gap, cy), Vector2(cx + tick_gap + tick_len, cy), COL_HUD_FAINT, 1.2)
	draw_line(Vector2(cx, cy - 4.0), Vector2(cx, cy + 4.0), COL_HUD_FAINT, 1.2)
	draw_circle(Vector2(cx, cy), 1.8 if compact else 2.4, COL_HUD)

	var font := ThemeDB.fallback_font
	var fsize := 9 if compact else 12

	# Bottom-left FOV & speed readout
	if font != null:
		var fov_txt := "90deg FPV · %.1f in/s" % absf(_speed_in_s) if not compact else "90deg FPV"
		draw_string(font, Vector2(x0 + 4.0, y1 - 4.0), fov_txt, HORIZONTAL_ALIGNMENT_LEFT, -1, fsize, COL_HUD)

	# Bearing-projected emerald AprilTag lock-on reticle
	var tag_vis := bool(_camera_read.get("tag_visible", false))
	if tag_vis:
		var tid := int(_camera_read.get("tag_id", 0))
		var trng := float(_camera_read.get("tag_range_in", -1.0))
		var tbearing := float(_camera_read.get("tag_bearing_rad", 0.0))
		# Positive local bearing = left of robot heading -> left side of image
		var norm_x := clampf(0.5 - (tbearing / (0.5 * PI)), 0.16, 0.84)
		var box_cx := lerpf(x0 + 18.0, x1 - 18.0, norm_x)
		var box_cy := cy - (4.0 if compact else 14.0)
		var b_half := (13.0 if compact else 28.0) * clampf(1.25 - maxf(0.0, trng) / 60.0, 0.72, 1.25)
		var brect := Rect2(box_cx - b_half, box_cy - b_half, 2.0 * b_half, 2.0 * b_half)
		draw_rect(brect, COL_TAG_FILL, true)
		var c_len := 5.0 if compact else 9.0
		_draw_corner(brect.position, Vector2(1.0, 1.0), c_len, COL_TAG, lw)
		_draw_corner(Vector2(brect.end.x, brect.position.y), Vector2(-1.0, 1.0), c_len, COL_TAG, lw)
		_draw_corner(Vector2(brect.position.x, brect.end.y), Vector2(1.0, -1.0), c_len, COL_TAG, lw)
		_draw_corner(brect.end, Vector2(-1.0, -1.0), c_len, COL_TAG, lw)
		if font != null:
			var tag_lbl := "TAG #%d · %.1f\"" % [tid, maxf(0.0, trng)]
			var lbl_w := float(tag_lbl.length()) * (5.8 if compact else 7.4) + 10.0
			var lbl_h := 14.0 if compact else 18.0
			var lx := clampf(box_cx - 0.5 * lbl_w, x0 + 2.0, x1 - lbl_w - 2.0)
			var ly := maxf(y0 + 2.0, brect.position.y - lbl_h - 3.0)
			draw_rect(Rect2(lx, ly, lbl_w, lbl_h), COL_PILL_BG, true)
			draw_rect(Rect2(lx, ly, lbl_w, lbl_h), COL_TAG, false, 1.0)
			draw_string(font, Vector2(lx + 4.0, ly + lbl_h - 3.5), tag_lbl, HORIZONTAL_ALIGNMENT_LEFT, -1, fsize, COL_TAG)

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
