class_name ReplayTimelineBar
extends Control

## Pure-_draw() interactive match replay timeline bar showing color-coded phase
## segments, milestone badges (ENTER, L1/L2/L3, EXCH, PARK), and wall/plush
## contact pins with direct click/drag scrubbing. Zero external textures.

signal scrub_requested(frame_idx: int)
signal fork_live_requested()

const COL_BG := Color(0.03, 0.05, 0.09, 0.96)
const COL_BORDER := Color(0.20, 0.30, 0.44, 0.95)
const COL_TEXT := Color(0.90, 0.94, 0.99, 1.0)
const COL_MUTED := Color(0.55, 0.65, 0.78, 1.0)
const COL_PLAYHEAD := Color(0.98, 0.99, 1.0, 1.0)
const COL_CYAN := Color(0.22, 0.74, 0.97, 1.0)
const COL_EMERALD := Color(0.20, 0.83, 0.60, 1.0)
const COL_AMBER := Color(0.98, 0.75, 0.14, 1.0)
const COL_CORAL := Color(0.97, 0.36, 0.36, 1.0)
const COL_TEAL := Color(0.18, 0.65, 0.70, 1.0)
const COL_SLATE := Color(0.25, 0.33, 0.45, 0.90)

var _frame_count: int = 0
var _current_index: int = 0
var _markers: Array[Dictionary] = []
var _phase_spans: Array[Dictionary] = []
var _dragging: bool = false
var _fork_btn: Button = null


func _init() -> void:
	name = "ReplayTimelineBar"
	custom_minimum_size = Vector2(180.0, 36.0)
	size_flags_horizontal = Control.SIZE_EXPAND_FILL
	mouse_filter = Control.MOUSE_FILTER_STOP
	tooltip_text = "Click or drag to scrub timeline; colored pins mark laps, pit exchange, park, and contacts"

	_fork_btn = Button.new()
	_fork_btn.name = "ReplayForkLiveBtn"
	_fork_btn.text = "Fork Live (K)"
	_fork_btn.tooltip_text = "Fork live 120 Hz Jolt simulation from scrubbed frame and pin Reference Ghost (K)"
	_fork_btn.focus_mode = Control.FOCUS_NONE
	_fork_btn.disabled = true
	_fork_btn.anchor_left = 1.0
	_fork_btn.anchor_right = 1.0
	_fork_btn.anchor_top = 0.0
	_fork_btn.anchor_bottom = 1.0
	_fork_btn.offset_left = -98.0
	_fork_btn.offset_right = -4.0
	_fork_btn.offset_top = 3.0
	_fork_btn.offset_bottom = -3.0
	_fork_btn.add_theme_font_size_override("font_size", 10)
	_fork_btn.add_theme_color_override("font_color", COL_TEXT)
	_fork_btn.add_theme_color_override("font_disabled_color", COL_MUTED)
	var sb_norm := StyleBoxFlat.new()
	sb_norm.bg_color = Color(0.08, 0.16, 0.24, 0.96)
	sb_norm.border_color = COL_EMERALD
	sb_norm.set_border_width_all(1)
	sb_norm.set_corner_radius_all(4)
	sb_norm.content_margin_left = 6
	sb_norm.content_margin_right = 6
	sb_norm.content_margin_top = 2
	sb_norm.content_margin_bottom = 2
	var sb_hover := sb_norm.duplicate() as StyleBoxFlat
	sb_hover.bg_color = Color(0.12, 0.25, 0.32, 1.0)
	var sb_dis := sb_norm.duplicate() as StyleBoxFlat
	sb_dis.border_color = COL_BORDER
	sb_dis.bg_color = Color(0.06, 0.09, 0.14, 0.75)
	_fork_btn.add_theme_stylebox_override("normal", sb_norm)
	_fork_btn.add_theme_stylebox_override("hover", sb_hover)
	_fork_btn.add_theme_stylebox_override("pressed", sb_hover)
	_fork_btn.add_theme_stylebox_override("disabled", sb_dis)
	_fork_btn.pressed.connect(func() -> void: fork_live_requested.emit())
	add_child(_fork_btn)


func get_fork_live_button() -> Button:
	return _fork_btn


func set_timeline_data(
	frame_count: int,
	current_index: int,
	markers: Array = [],
	phase_spans: Array = []
) -> void:
	_frame_count = maxi(0, frame_count)
	_current_index = clampi(current_index, 0, maxi(0, _frame_count - 1))
	_markers.clear()
	for m in markers:
		if m is Dictionary:
			_markers.append((m as Dictionary).duplicate())
	_phase_spans.clear()
	for sp in phase_spans:
		if sp is Dictionary:
			_phase_spans.append((sp as Dictionary).duplicate())
	if _fork_btn != null:
		_fork_btn.disabled = (_frame_count <= 0)
	queue_redraw()


func get_last_render_summary() -> Dictionary:
	var contact_cnt := 0
	var milestone_cnt := 0
	for m in _markers:
		var k := str(m.get("kind", ""))
		if k == "gray_wall" or k == "vehicle":
			contact_cnt += 1
		else:
			milestone_cnt += 1
	return {
		"frame_count": _frame_count,
		"current_index": _current_index,
		"marker_count": _markers.size(),
		"contact_marker_count": contact_cnt,
		"milestone_marker_count": milestone_cnt,
		"phase_span_count": _phase_spans.size(),
		"fork_live_available": _frame_count > 0,
	}


func _gui_input(event: InputEvent) -> void:
	if _frame_count <= 1:
		return
	if event is InputEventMouseButton:
		var mb := event as InputEventMouseButton
		if mb.button_index == MOUSE_BUTTON_LEFT:
			_dragging = mb.pressed
			if mb.pressed:
				_emit_scrub_for_x(mb.position.x)
				accept_event()
	elif event is InputEventMouseMotion and _dragging:
		_emit_scrub_for_x((event as InputEventMouseMotion).position.x)
		accept_event()


func _track_bounds() -> Vector2:
	var pad_x := 8.0
	var right_reserve := 104.0 if (_fork_btn != null and _fork_btn.visible and size.x >= 200.0) else pad_x
	var track_w := maxf(8.0, size.x - pad_x - right_reserve)
	return Vector2(pad_x, track_w)


func _emit_scrub_for_x(local_x: float) -> void:
	var bounds := _track_bounds()
	var pad_x := bounds.x
	var track_w := maxf(1.0, bounds.y)
	var frac := clampf((local_x - pad_x) / track_w, 0.0, 1.0)
	var idx := int(roundf(frac * float(maxi(1, _frame_count - 1))))
	idx = clampi(idx, 0, maxi(0, _frame_count - 1))
	_current_index = idx
	queue_redraw()
	scrub_requested.emit(idx)


static func _phase_color(phase: String) -> Color:
	match phase:
		"ENTER":
			return COL_TEAL
		"LAP":
			return COL_CYAN
		"TO_PIT", "EXIT_PIT":
			return COL_AMBER
		"EXCHANGE", "PARK", "DONE":
			return COL_EMERALD
		"STOPPED":
			return COL_CORAL
		_:
			return COL_SLATE


static func _marker_color(kind: String) -> Color:
	match kind:
		"gray_wall":
			return COL_AMBER
		"vehicle":
			return COL_CORAL
		"lap":
			return COL_CYAN
		"exchange", "park", "done":
			return COL_EMERALD
		"stopped":
			return COL_CORAL
		_:
			return COL_TEAL


func _draw() -> void:
	var rect := Rect2(Vector2.ZERO, size)
	if rect.size.x < 24.0 or rect.size.y < 16.0:
		return
	var font := ThemeDB.fallback_font
	draw_rect(rect, COL_BG, true)
	draw_rect(rect, COL_BORDER, false, 1.0)

	var bounds := _track_bounds()
	var track_x0 := bounds.x
	var track_w := bounds.y
	var bar_y := rect.size.y - 12.0
	var bar_h := 7.0

	# Base track bar
	draw_rect(Rect2(track_x0, bar_y, track_w, bar_h), Color(0.10, 0.14, 0.22, 1.0), true)

	if _frame_count <= 1:
		if font != null:
			draw_string(font, Vector2(track_x0 + 4.0, 12.0), "No replay frames recorded", HORIZONTAL_ALIGNMENT_LEFT, track_w - 8.0, 10, COL_MUTED)
		return

	var denom := float(maxi(1, _frame_count - 1))
	# Phase color ribbon
	for sp in _phase_spans:
		var f0 := clampf(float(sp.get("start_idx", 0)) / denom, 0.0, 1.0)
		var f1 := clampf(float(sp.get("end_idx", 0)) / denom, f0, 1.0)
		var sx := track_x0 + f0 * track_w
		var sw := maxf(2.0, (f1 - f0) * track_w)
		var col := _phase_color(str(sp.get("phase", "")))
		draw_rect(Rect2(sx, bar_y, sw, bar_h), Color(col.r, col.g, col.b, 0.58), true)

	# Progress highlight up to playhead
	var play_frac := clampf(float(_current_index) / denom, 0.0, 1.0)
	var play_x := track_x0 + play_frac * track_w
	draw_rect(Rect2(track_x0, bar_y + bar_h - 2.0, maxf(1.0, play_x - track_x0), 2.0), COL_CYAN, true)

	# Event & contact markers (label row y=2..12; track bar y=bar_y..bar_y+bar_h)
	var last_label_x := -100.0
	for m in _markers:
		var fi := int(m.get("frame_idx", 0))
		var mf := clampf(float(fi) / denom, 0.0, 1.0)
		var mx := track_x0 + mf * track_w
		var kind := str(m.get("kind", ""))
		var lbl := str(m.get("label", ""))
		var mcol := _marker_color(kind)
		var is_contact := (kind == "gray_wall" or kind == "vehicle")
		if is_contact:
			draw_line(Vector2(mx, bar_y - 2.0), Vector2(mx, bar_y + bar_h + 2.0), mcol, 2.0)
			draw_circle(Vector2(mx, bar_y - 3.5), 2.5, mcol)
		else:
			draw_line(Vector2(mx, bar_y - 3.0), Vector2(mx, bar_y + bar_h + 1.0), mcol, 1.5)
			if font != null and not lbl.is_empty() and (mx - last_label_x) >= 32.0:
				var tx := clampf(mx - 10.0, track_x0, track_x0 + track_w - 30.0)
				draw_string(font, Vector2(tx, 11.0), lbl, HORIZONTAL_ALIGNMENT_LEFT, 36.0, 9, mcol)
				last_label_x = mx

	# Playhead needle + cap (stays strictly below top marker text row so needle never overlaps ENT/L1/EXCH labels)
	var needle_top := maxf(14.5, bar_y - 5.0)
	draw_line(Vector2(play_x, needle_top), Vector2(play_x, rect.size.y - 2.0), COL_PLAYHEAD, 2.0)
	var tri := PackedVector2Array([
		Vector2(play_x - 4.0, needle_top),
		Vector2(play_x + 4.0, needle_top),
		Vector2(play_x, bar_y),
	])
	draw_colored_polygon(tri, COL_PLAYHEAD)
