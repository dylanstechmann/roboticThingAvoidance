class_name TelemetryChartPanel
extends Control

## Zero-allocation Pit-Wall 4-channel rolling telemetry sparkline panel drawn via Control._draw().
## Tracks Speed (in/s), Bus Voltage (V), Tire Slip Ratio (0..1), and EKF Position Error (in)
## at 10 Hz over a rolling 150-sample (15 s) window.

const MAX_SAMPLES: int = 150
const SAMPLE_INTERVAL_S: float = 0.10

const COL_BG := Color(0.043, 0.067, 0.102, 0.96)
const COL_LANE_BG := Color(0.068, 0.098, 0.145, 0.90)
const COL_GRID := Color(0.18, 0.25, 0.34, 0.55)
const COL_BORDER := Color(0.16, 0.23, 0.32, 0.90)
const COL_TEXT := Color(0.86, 0.91, 0.96, 0.95)
const COL_MUTED := Color(0.56, 0.65, 0.76, 0.88)

const COL_SPEED := Color(0.133, 0.827, 0.933, 1.0)    # #22d3ee cyan
const COL_BUS_V := Color(0.063, 0.725, 0.506, 1.0)    # #10b981 emerald
const COL_BUS_SAG := Color(0.961, 0.620, 0.043, 1.0)  # #f59e0b amber
const COL_BUS_CRIT := Color(0.937, 0.267, 0.267, 1.0) # #ef4444 red
const COL_SLIP := Color(0.961, 0.620, 0.043, 1.0)     # #f59e0b amber
const COL_EKF := Color(0.655, 0.545, 0.980, 1.0)      # #a78bfa violet

var _times: PackedFloat32Array = PackedFloat32Array()
var _speed: PackedFloat32Array = PackedFloat32Array()
var _bus_v: PackedFloat32Array = PackedFloat32Array()
var _slip: PackedFloat32Array = PackedFloat32Array()
var _ekf_err: PackedFloat32Array = PackedFloat32Array()
var _last_t_s: float = -1.0


func _init() -> void:
	name = "TelemetryChartPanel"
	custom_minimum_size = Vector2(200.0, 156.0)
	size_flags_horizontal = Control.SIZE_EXPAND_FILL
	mouse_filter = Control.MOUSE_FILTER_IGNORE


func clear_samples() -> void:
	_times.clear()
	_speed.clear()
	_bus_v.clear()
	_slip.clear()
	_ekf_err.clear()
	_last_t_s = -1.0
	queue_redraw()


func push_sample(
	t_s: float,
	speed_in_s: float,
	bus_v: float,
	slip_ratio: float,
	ekf_err_in: float
) -> bool:
	if not is_finite(t_s):
		return false
	if _last_t_s >= 0.0 and t_s < _last_t_s - 1e-4:
		clear_samples()
	if _last_t_s >= 0.0 and (t_s - _last_t_s) < SAMPLE_INTERVAL_S - 1e-4:
		return false

	_last_t_s = t_s
	var s_val := absf(speed_in_s) if is_finite(speed_in_s) else 0.0
	var v_val := clampf(bus_v, 0.0, 24.0) if is_finite(bus_v) else 0.0
	var sl_val := clampf(slip_ratio, 0.0, 1.0) if is_finite(slip_ratio) else 0.0
	var ek_val := maxf(0.0, ekf_err_in) if is_finite(ekf_err_in) else 0.0

	if _times.size() >= MAX_SAMPLES:
		_times.remove_at(0)
		_speed.remove_at(0)
		_bus_v.remove_at(0)
		_slip.remove_at(0)
		_ekf_err.remove_at(0)

	_times.append(t_s)
	_speed.append(s_val)
	_bus_v.append(v_val)
	_slip.append(sl_val)
	_ekf_err.append(ek_val)
	queue_redraw()
	return true


func get_sample_count() -> int:
	return _times.size()


func get_latest_values() -> Dictionary:
	var n := _times.size()
	if n == 0:
		return {"count": 0, "t_s": 0.0, "speed_in_s": 0.0, "bus_v": 0.0, "slip_ratio": 0.0, "ekf_err_in": 0.0}
	var last := n - 1
	return {
		"count": n,
		"t_s": float(_times[last]),
		"speed_in_s": float(_speed[last]),
		"bus_v": float(_bus_v[last]),
		"slip_ratio": float(_slip[last]),
		"ekf_err_in": float(_ekf_err[last]),
	}


func _draw() -> void:
	var w := size.x
	var h := size.y
	if w < 40.0 or h < 40.0:
		return

	draw_rect(Rect2(Vector2.ZERO, size), COL_BG, true)
	draw_rect(Rect2(Vector2.ZERO, size), COL_BORDER, false, 1.0)

	var pad := 6.0
	var gap := 4.0
	var inner_w := maxf(20.0, w - 2.0 * pad)
	var lane_h := maxf(24.0, (h - 2.0 * pad - 3.0 * gap) * 0.25)

	var spd_max := 18.0
	var ekf_max := 2.0
	var n := _times.size()
	for i in range(n):
		spd_max = maxf(spd_max, float(_speed[i]) * 1.15)
		ekf_max = maxf(ekf_max, float(_ekf_err[i]) * 1.15)

	var last_v := float(_bus_v[n - 1]) if n > 0 else 12.0
	var bus_col := COL_BUS_V
	if last_v > 0.1 and last_v < 9.5:
		bus_col = COL_BUS_CRIT
	elif last_v > 0.1 and last_v < 10.5:
		bus_col = COL_BUS_SAG

	_draw_lane(
		Rect2(pad, pad + 0.0 * (lane_h + gap), inner_w, lane_h),
		"SPD",
		"%.1f in/s" % (float(_speed[n - 1]) if n > 0 else 0.0),
		_speed,
		0.0,
		spd_max,
		COL_SPEED,
		-1.0
	)
	_draw_lane(
		Rect2(pad, pad + 1.0 * (lane_h + gap), inner_w, lane_h),
		"BUS",
		"%.2f V" % last_v,
		_bus_v,
		8.0,
		13.0,
		bus_col,
		10.5
	)
	_draw_lane(
		Rect2(pad, pad + 2.0 * (lane_h + gap), inner_w, lane_h),
		"SLIP",
		"%d%%" % int(roundf((float(_slip[n - 1]) if n > 0 else 0.0) * 100.0)),
		_slip,
		0.0,
		1.0,
		COL_SLIP,
		0.5
	)
	_draw_lane(
		Rect2(pad, pad + 3.0 * (lane_h + gap), inner_w, lane_h),
		"EKF",
		"%.2f in" % (float(_ekf_err[n - 1]) if n > 0 else 0.0),
		_ekf_err,
		0.0,
		ekf_max,
		COL_EKF,
		1.0
	)


func _draw_lane(
	rect: Rect2,
	label_txt: String,
	value_txt: String,
	series: PackedFloat32Array,
	y_min: float,
	y_max: float,
	col: Color,
	ref_val: float
) -> void:
	draw_rect(rect, COL_LANE_BG, true)
	draw_rect(rect, Color(COL_GRID.r, COL_GRID.g, COL_GRID.b, 0.35), false, 1.0)

	var mid_y := rect.position.y + rect.size.y * 0.5
	draw_line(
		Vector2(rect.position.x + 1.0, mid_y),
		Vector2(rect.end.x - 1.0, mid_y),
		Color(COL_GRID.r, COL_GRID.g, COL_GRID.b, 0.28),
		1.0
	)

	var denom := maxf(1e-5, y_max - y_min)
	if ref_val >= y_min and ref_val <= y_max:
		var rf := clampf((ref_val - y_min) / denom, 0.0, 1.0)
		var ry := rect.end.y - 3.0 - rf * (rect.size.y - 6.0)
		draw_dashed_line(
			Vector2(rect.position.x + 2.0, ry),
			Vector2(rect.end.x - 2.0, ry),
			Color(col.r, col.g, col.b, 0.28),
			1.0,
			4.0
		)

	var n := series.size()
	var plot_x0 := rect.position.x + 3.0
	var plot_w := maxf(8.0, rect.size.x - 6.0)
	var plot_y0 := rect.position.y + 11.0
	var plot_h := maxf(6.0, rect.size.y - 14.0)

	if n >= 2:
		var pts := PackedVector2Array()
		pts.resize(n)
		var x_denom := float(maxi(1, MAX_SAMPLES - 1))
		var x_offset := float(MAX_SAMPLES - n)
		for i in range(n):
			var xf := (x_offset + float(i)) / x_denom
			var yf := clampf((float(series[i]) - y_min) / denom, 0.0, 1.0)
			pts[i] = Vector2(plot_x0 + xf * plot_w, plot_y0 + (1.0 - yf) * plot_h)

		var fill_pts := PackedVector2Array()
		fill_pts.append(Vector2(pts[0].x, rect.end.y - 1.0))
		fill_pts.append_array(pts)
		fill_pts.append(Vector2(pts[n - 1].x, rect.end.y - 1.0))
		draw_colored_polygon(fill_pts, Color(col.r, col.g, col.b, 0.14))
		draw_polyline(pts, col, 1.6, true)
		draw_circle(pts[n - 1], 2.4, col)
	elif n == 1:
		var yf1 := clampf((float(series[0]) - y_min) / denom, 0.0, 1.0)
		var p1 := Vector2(plot_x0 + plot_w, plot_y0 + (1.0 - yf1) * plot_h)
		draw_circle(p1, 2.4, col)

	var font := ThemeDB.fallback_font
	if font != null:
		var fsize := 10
		draw_string(font, Vector2(rect.position.x + 4.0, rect.position.y + 10.0), label_txt, HORIZONTAL_ALIGNMENT_LEFT, -1, fsize, COL_MUTED)
		draw_string(font, Vector2(rect.position.x + 4.0, rect.position.y + 10.0), value_txt, HORIZONTAL_ALIGNMENT_RIGHT, rect.size.x - 8.0, fsize, col)
