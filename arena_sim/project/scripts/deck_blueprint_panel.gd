class_name DeckBlueprintPanel
extends Control

## Pure Control._draw() live interactive 2D parametric CAD deck blueprint preview
## mounted inside the Assembly & BOM tab.
## Renders the active parametric deck outer contour, wheel & front-intake cutouts,
## color-coded mounting & E-stop holes, dashed centerlines, true-scale 100 mm
## calibration bar, interactive hole hover/click inspection, and live fit metrics
## (dimensions, track width, caster riser height, minimum ligament, pass/fail
## status, and honest synthetic/unmeasured notice).
## Zero child nodes, zero extra viewports; MOUSE_FILTER_PASS preserves drawer scroll.

const CALIBRATION_BAR_MM := 100.0
const SIZING_BOX_MM := 254.0
const START_CUBE_MM := 304.8
const DIVIDER_1X1_HEIGHT_MM := 25.4
const DIVIDER_1X2_HEIGHT_MM := 38.1
const DEFAULT_PIT_RAIL_MM := 14.0
const FRONT_SKIRT_MM := 18.0
const WEDGE_TOE_MM := 1.5
const CASTER_MOUNT_Z_MM := 16.695
const PUBLISHED_D_SHAFT_MM := 16.0
const HISTORICAL_D_SHAFT_MM := 22.0
const VALID_VIEW_MODES: Array[String] = ["top", "side", "axle"]
const SYNTHETIC_NOTICE := "SYNTHETIC / UNMEASURED CAD TEMPLATE — verify with calipers before cutting."

signal blueprint_state_changed()

const COL_BG := Color(0.035, 0.058, 0.098, 0.98)
const COL_PANEL := Color(0.058, 0.090, 0.142, 0.96)
const COL_BORDER := Color(0.16, 0.24, 0.34, 0.94)
const COL_GRID := Color(0.14, 0.24, 0.36, 0.32)
const COL_CENTERLINE := Color(0.54, 0.66, 0.78, 0.45)
const COL_DECK_FILL := Color(0.10, 0.20, 0.32, 0.78)
const COL_DECK_STROKE := Color(0.18, 0.86, 0.98, 0.98)
const COL_WHEEL_FILL := Color(0.14, 0.56, 0.72, 0.22)
const COL_WHEEL_STROKE := Color(0.24, 0.78, 0.96, 0.65)
const COL_SWEEP_STROKE := Color(0.24, 0.78, 0.96, 0.42)
const COL_MOTOR_FILL := Color(0.38, 0.62, 0.96, 0.22)
const COL_MOTOR_STROKE := Color(0.45, 0.72, 1.0, 0.84)
const COL_MEASURE := Color(1.0, 0.84, 0.20, 0.98)
const COL_INTAKE_STROKE := Color(0.961, 0.620, 0.043, 0.72)
const COL_TEXT := Color(0.90, 0.94, 0.98, 0.96)
const COL_MUTED := Color(0.58, 0.68, 0.80, 0.90)
const COL_PASS := Color(0.063, 0.725, 0.506, 1.0)     # emerald
const COL_WARN := Color(0.961, 0.620, 0.043, 1.0)     # amber
const COL_FAIL := Color(0.937, 0.267, 0.267, 1.0)     # crimson

const HOLE_COLORS: Dictionary = {
	"motor": Color(0.133, 0.827, 0.933, 1.0),    # cyan
	"caster": Color(0.063, 0.725, 0.506, 1.0),   # emerald
	"skid": Color(0.961, 0.620, 0.043, 1.0),     # amber
	"pico": Color(0.655, 0.545, 0.980, 1.0),     # violet
	"battery": Color(0.376, 0.647, 0.980, 1.0),  # sky blue
	"estop": Color(0.937, 0.267, 0.267, 1.0),    # crimson
}

const LEGEND_ITEMS: Array = [
	["motor", "Mtr"],
	["caster", "Cst"],
	["skid", "Skid"],
	["pico", "Pico"],
	["battery", "Bat"],
	["estop", "E-Stop"],
]

var _geom: Dictionary = {}
var _fit: Dictionary = {}
var _config_sig: String = ""
var _view_mode: String = "top"
var _divider_height_mm: float = DIVIDER_1X1_HEIGHT_MM
var _pit_rail_height_mm: float = DEFAULT_PIT_RAIL_MM
var _show_grid: bool = true
var _measure_mode: bool = false
var _show_wheel_sweep: bool = true
var _show_motor_bodies: bool = false
var _show_sizing_box: bool = false
var _meas_a: Dictionary = {}
var _meas_b: Dictionary = {}
var _hover_canvas_mm: Vector2 = Vector2.ZERO
var _hover_in_canvas: bool = false
var _hovered_hole_idx: int = -1
var _selected_hole_idx: int = -1
var _last_center_px: Vector2 = Vector2.ZERO
var _last_scale_px_per_mm: float = 0.5
var _last_canvas_rect: Rect2 = Rect2()


func _init() -> void:
	name = "DeckBlueprintPanel"
	custom_minimum_size = Vector2(220.0, 268.0)
	size_flags_horizontal = Control.SIZE_EXPAND_FILL
	mouse_filter = Control.MOUSE_FILTER_PASS


func _notification(what: int) -> void:
	if what == NOTIFICATION_MOUSE_EXIT:
		var dirty := _hovered_hole_idx >= 0 or _hover_in_canvas
		_hovered_hole_idx = -1
		_hover_in_canvas = false
		if dirty:
			queue_redraw()


func _gui_input(event: InputEvent) -> void:
	if event is InputEventMouseMotion:
		var m := event as InputEventMouseMotion
		var hit := _hit_test_hole(m.position)
		var in_cv := _last_canvas_rect.size.x > 0.0 and _last_canvas_rect.has_point(m.position)
		var changed := hit != _hovered_hole_idx or in_cv != _hover_in_canvas
		_hovered_hole_idx = hit
		_hover_in_canvas = in_cv
		if in_cv and _last_scale_px_per_mm > 1e-4:
			_hover_canvas_mm = _px_to_mm(m.position)
			if _measure_mode and not _meas_a.is_empty() and _meas_b.is_empty():
				changed = true
		if changed:
			queue_redraw()
	elif event is InputEventMouseButton:
		var mb := event as InputEventMouseButton
		if mb.button_index == MOUSE_BUTTON_LEFT and mb.pressed:
			var hit := _hit_test_hole(mb.position)
			if _measure_mode and _last_canvas_rect.size.x > 0.0 and _last_canvas_rect.has_point(mb.position):
				var anchor := _make_measure_anchor(hit, mb.position)
				if _meas_a.is_empty() or not _meas_b.is_empty():
					_meas_a = anchor
					_meas_b = {}
				else:
					var same_hole := (hit >= 0 and int(_meas_a.get("hole_idx", -1)) == hit)
					var a_v := Vector2(float(_meas_a.get("x_mm", 0.0)), float(_meas_a.get("y_mm", 0.0)))
					var b_v := Vector2(float(anchor.get("x_mm", 0.0)), float(anchor.get("y_mm", 0.0)))
					if not same_hole and a_v.distance_to(b_v) >= 0.2:
						_meas_b = anchor
				queue_redraw()
				blueprint_state_changed.emit()
				accept_event()
			elif hit >= 0:
				_selected_hole_idx = -1 if (_selected_hole_idx == hit) else hit
				queue_redraw()
				blueprint_state_changed.emit()
				accept_event()
			elif _last_canvas_rect.size.x > 0.0 and _last_canvas_rect.has_point(mb.position):
				_selected_hole_idx = -1
				_show_grid = not _show_grid
				queue_redraw()
				blueprint_state_changed.emit()
				accept_event()
			elif _selected_hole_idx >= 0:
				_selected_hole_idx = -1
				queue_redraw()
				blueprint_state_changed.emit()


func update_from_config(cfg: RobotConfig) -> void:
	var c := cfg if cfg != null else RobotConfig.default_config(null)
	var sig := "%s|%s|%s|%.3f|%.3f|%.2f|%.2f|%.2f|%s|%.2f|%.2f|%.3f|%.3f|%.3f|%.2f|%.2f" % [
		c.chassis_id,
		c.chassis_shape,
		c.mechanism_id,
		c.chassis_width_in,
		c.chassis_length_in,
		c.track_mm,
		c.wheel_diameter_mm,
		c.wheel_width_mm,
		str(c.has_pickup),
		c.motor_l_mm,
		c.hub_offset_mm,
		c.mechanism_length_extra_in,
		c.mechanism_height_in,
		c.sensor_height_in,
		c.deck_height_mm,
		c.intake_width_mm,
	]
	if sig == _config_sig and not _geom.is_empty():
		return
	_config_sig = sig
	_geom = HardwareBridge.build_deck_geometry(c)
	_fit = HardwareBridge.build_deck_fit_report_dict(c)
	_hovered_hole_idx = -1
	_selected_hole_idx = -1
	_meas_a.clear()
	_meas_b.clear()
	_recompute_canvas_transform()
	queue_redraw()


func update_from_dict(rc: Dictionary, catalog: ArenaCatalog = null) -> void:
	if rc.is_empty():
		update_from_config(RobotConfig.default_config(catalog))
		return
	var res := RobotConfig.from_dict(rc, catalog)
	var parsed := res.get("config", null) as RobotConfig
	update_from_config(parsed if parsed != null else RobotConfig.default_config(catalog))


func set_show_grid(enabled: bool) -> void:
	_show_grid = enabled
	queue_redraw()


func set_view_mode(mode: String) -> Dictionary:
	var clean := mode.strip_edges().to_lower()
	if not (clean in VALID_VIEW_MODES):
		clean = "top"
	if clean != _view_mode:
		_view_mode = clean
		_hovered_hole_idx = -1
		_selected_hole_idx = -1
		_meas_a.clear()
		_meas_b.clear()
	_recompute_canvas_transform()
	queue_redraw()
	blueprint_state_changed.emit()
	return get_blueprint_summary()


func get_view_mode() -> String:
	return _view_mode


func set_blueprint_options(opts: Dictionary) -> Dictionary:
	if opts.has("view_mode"):
		var clean_v := str(opts["view_mode"]).strip_edges().to_lower()
		if clean_v in VALID_VIEW_MODES and clean_v != _view_mode:
			_view_mode = clean_v
			_hovered_hole_idx = -1
			_selected_hole_idx = -1
			_meas_a.clear()
			_meas_b.clear()
	if opts.has("divider_height_mm") and is_finite(float(opts["divider_height_mm"])):
		_divider_height_mm = clampf(float(opts["divider_height_mm"]), 5.0, 80.0)
	if opts.has("pit_rail_height_mm") and is_finite(float(opts["pit_rail_height_mm"])):
		_pit_rail_height_mm = clampf(float(opts["pit_rail_height_mm"]), 0.0, 40.0)
	if opts.has("measure_mode"):
		_measure_mode = bool(opts["measure_mode"])
	if opts.has("show_grid"):
		_show_grid = bool(opts["show_grid"])
	if opts.has("show_wheel_sweep"):
		_show_wheel_sweep = bool(opts["show_wheel_sweep"])
	if opts.has("show_motor_bodies"):
		_show_motor_bodies = bool(opts["show_motor_bodies"])
	if opts.has("show_sizing_box"):
		_show_sizing_box = bool(opts["show_sizing_box"])
	_recompute_canvas_transform()
	queue_redraw()
	blueprint_state_changed.emit()
	return get_blueprint_summary()


func clear_measurement() -> void:
	_meas_a.clear()
	_meas_b.clear()
	_recompute_canvas_transform()
	queue_redraw()
	blueprint_state_changed.emit()


func measure_holes(idx_a: int, idx_b: int) -> Dictionary:
	if _geom.is_empty():
		update_from_config(RobotConfig.default_config(null))
	var holes_arr: Array = _geom.get("holes", []) as Array
	if idx_a < 0 or idx_a >= holes_arr.size() or idx_b < 0 or idx_b >= holes_arr.size():
		return {"ok": false, "error": "Hole indices (%d, %d) out of range (0..%d)" % [idx_a, idx_b, holes_arr.size() - 1]}
	if idx_a == idx_b:
		return {"ok": false, "error": "Choose two distinct holes to measure distance and ligament"}
	var ha: Dictionary = holes_arr[idx_a] as Dictionary
	var hb: Dictionary = holes_arr[idx_b] as Dictionary
	_meas_a = {
		"x_mm": float(ha.get("x", 0.0)),
		"y_mm": float(ha.get("y", 0.0)),
		"hole_idx": idx_a,
		"hole_r_mm": 0.5 * float(ha.get("d", 3.0)),
		"label": str(ha.get("label", ha.get("kind", "Hole A"))),
	}
	_meas_b = {
		"x_mm": float(hb.get("x", 0.0)),
		"y_mm": float(hb.get("y", 0.0)),
		"hole_idx": idx_b,
		"hole_r_mm": 0.5 * float(hb.get("d", 3.0)),
		"label": str(hb.get("label", hb.get("kind", "Hole B"))),
	}
	_measure_mode = true
	queue_redraw()
	blueprint_state_changed.emit()
	return {"ok": true, "measurement": get_measurement()}


func measure_points_mm(pt_a: Vector2, pt_b: Vector2) -> Dictionary:
	if not (is_finite(pt_a.x) and is_finite(pt_a.y) and is_finite(pt_b.x) and is_finite(pt_b.y)):
		return {"ok": false, "error": "Measurement points must be finite"}
	_meas_a = {"x_mm": pt_a.x, "y_mm": pt_a.y, "hole_idx": -1, "hole_r_mm": 0.0, "label": "Pt A"}
	_meas_b = {"x_mm": pt_b.x, "y_mm": pt_b.y, "hole_idx": -1, "hole_r_mm": 0.0, "label": "Pt B"}
	_measure_mode = true
	queue_redraw()
	blueprint_state_changed.emit()
	return {"ok": true, "measurement": get_measurement()}


func _active_feature_points() -> Array:
	if _view_mode == "top":
		return _geom.get("holes", []) as Array
	return _get_section_anchors(_view_mode)


func _make_measure_anchor(hole_idx: int, pos_px: Vector2) -> Dictionary:
	var feat_arr: Array = _active_feature_points()
	if hole_idx >= 0 and hole_idx < feat_arr.size():
		var hd: Dictionary = feat_arr[hole_idx] as Dictionary
		return {
			"x_mm": float(hd.get("x", 0.0)),
			"y_mm": float(hd.get("y", 0.0)),
			"hole_idx": hole_idx,
			"hole_r_mm": 0.5 * float(hd.get("d", 3.0)) if _view_mode == "top" else 0.0,
			"label": str(hd.get("label", hd.get("kind", "Pt"))),
		}
	var pt := _px_to_mm(pos_px)
	return {
		"x_mm": snappedf(pt.x, 0.1),
		"y_mm": snappedf(pt.y, 0.1),
		"hole_idx": -1,
		"hole_r_mm": 0.0,
		"label": "Pt",
	}


func get_measurement() -> Dictionary:
	if _meas_a.is_empty():
		return {"active": false, "has_a": false, "has_b": false, "view_mode": _view_mode}
	var ax := float(_meas_a.get("x_mm", 0.0))
	var ay := float(_meas_a.get("y_mm", 0.0))
	var ha := int(_meas_a.get("hole_idx", -1))
	var ra := float(_meas_a.get("hole_r_mm", 0.0))
	if _meas_b.is_empty():
		return {
			"active": false,
			"has_a": true,
			"has_b": false,
			"view_mode": _view_mode,
			"a_mm": [snappedf(ax, 0.1), snappedf(ay, 0.1)],
			"hole_a_index": ha,
			"label_a": str(_meas_a.get("label", "A")),
		}
	var bx := float(_meas_b.get("x_mm", 0.0))
	var by := float(_meas_b.get("y_mm", 0.0))
	var hb := int(_meas_b.get("hole_idx", -1))
	var rb := float(_meas_b.get("hole_r_mm", 0.0))
	var dx := bx - ax
	var dy := by - ay
	var dist := Vector2(dx, dy).length()
	var has_lig := (_view_mode == "top") and (ha >= 0 or hb >= 0)
	var lig := maxf(0.0, dist - ra - rb) if has_lig else dist
	var kind := "hole_to_hole" if (ha >= 0 and hb >= 0 and _view_mode == "top") else ("hole_to_point" if has_lig else ("section_to_section" if (ha >= 0 and hb >= 0) else "point_to_point"))
	return {
		"active": true,
		"has_a": true,
		"has_b": true,
		"view_mode": _view_mode,
		"kind": kind,
		"a_mm": [snappedf(ax, 0.1), snappedf(ay, 0.1)],
		"b_mm": [snappedf(bx, 0.1), snappedf(by, 0.1)],
		"hole_a_index": ha,
		"hole_b_index": hb,
		"label_a": str(_meas_a.get("label", "A")),
		"label_b": str(_meas_b.get("label", "B")),
		"dx_mm": snappedf(dx, 0.1),
		"dy_mm": snappedf(dy, 0.1),
		"dz_mm": snappedf(dy, 0.1) if _view_mode != "top" else 0.0,
		"center_dist_mm": snappedf(dist, 0.1),
		"has_ligament": has_lig,
		"ligament_mm": snappedf(lig, 0.1),
	}


func _px_to_mm(pos_px: Vector2) -> Vector2:
	var s := maxf(1e-4, _last_scale_px_per_mm)
	return Vector2(
		(pos_px.x - _last_center_px.x) / s,
		(_last_center_px.y - pos_px.y) / s
	)


func get_blueprint_summary() -> Dictionary:
	if _geom.is_empty() or _fit.is_empty():
		update_from_config(RobotConfig.default_config(null))
	_recompute_canvas_transform()
	var c := _geom.get("config", null) as RobotConfig
	var gates: Dictionary = _geom.get("gates", {}) as Dictionary
	var deck_d: Dictionary = _fit.get("deck", {}) as Dictionary
	var stack_d: Dictionary = _fit.get("stack", {}) as Dictionary
	var lat_d: Dictionary = _fit.get("lateral", {}) as Dictionary
	var holes_arr: Array = _geom.get("holes", []) as Array
	var outer_pts: Array = _geom.get("outer_pts", []) as Array
	var kind_counts: Dictionary = {}
	var estop_idx := -1
	for i in range(holes_arr.size()):
		var h_v: Variant = holes_arr[i]
		if h_v is Dictionary:
			var k := str((h_v as Dictionary).get("kind", "other"))
			kind_counts[k] = int(kind_counts.get(k, 0)) + 1
			if k == "estop" and estop_idx < 0:
				estop_idx = i
	var g_rect := get_global_rect() if is_inside_tree() else Rect2(Vector2.ZERO, size)
	var vp_sz := get_viewport_rect().size if is_inside_tree() else Vector2(1280.0, 720.0)
	var canvas_g := Rect2(g_rect.position + _last_canvas_rect.position, _last_canvas_rect.size)
	var sample_idx := estop_idx if estop_idx >= 0 else (0 if not holes_arr.is_empty() else -1)
	var sample_b_idx := -1
	for i in range(holes_arr.size()):
		if i != sample_idx:
			var hk := str((holes_arr[i] as Dictionary).get("kind", ""))
			if hk == "motor" or sample_b_idx < 0:
				sample_b_idx = i
				if hk == "motor":
					break
	var sample_hole_global := []
	var sample_hole_b_global := []
	if sample_idx >= 0 and _last_scale_px_per_mm > 1e-4 and _last_canvas_rect.size.x > 0.0:
		var sh_d: Dictionary = holes_arr[sample_idx] as Dictionary
		var sh_px := g_rect.position + _mm_to_px(Vector2(float(sh_d.get("x", 0.0)), float(sh_d.get("y", 0.0))))
		sample_hole_global = [snappedf(sh_px.x, 0.1), snappedf(sh_px.y, 0.1)]
	if sample_b_idx >= 0 and _last_scale_px_per_mm > 1e-4 and _last_canvas_rect.size.x > 0.0:
		var shb_d: Dictionary = holes_arr[sample_b_idx] as Dictionary
		var shb_px := g_rect.position + _mm_to_px(Vector2(float(shb_d.get("x", 0.0)), float(shb_d.get("y", 0.0))))
		sample_hole_b_global = [snappedf(shb_px.x, 0.1), snappedf(shb_px.y, 0.1)]
	var riser_mm := float(stack_d.get("caster_riser_mm", 0.0))
	var tol_checks: Dictionary = (_geom.get("tolerance_checks", {}) as Dictionary).duplicate(true) if (_geom.get("tolerance_checks", null) is Dictionary) else {}
	var stackup := _compute_stackup_checks()
	return {
		"view_mode": _view_mode,
		"chassis_id": str(_fit.get("chassis_id", c.chassis_id if c != null else "")),
		"chassis_shape": str(_fit.get("chassis_shape", c.chassis_shape if c != null else "")),
		"mechanism_id": str(_fit.get("mechanism_id", c.mechanism_id if c != null else "")),
		"width_mm": float(deck_d.get("width_mm", 0.0)),
		"length_mm": float(deck_d.get("length_mm", 0.0)),
		"thickness_mm": float(deck_d.get("thickness_mm", 5.0)),
		"track_mm": float(lat_d.get("track_mm", 0.0)),
		"wheel_diameter_mm": float(stack_d.get("wheel_diameter_mm", 80.0)),
		"motor_gap_mm": float(lat_d.get("motor_gap_mm", 0.0)),
		"motor_gap_pass": bool(gates.get("motor_gap_pass", false)),
		"sizing_box_pass": bool(gates.get("sizing_box_pass", false)),
		"caster_riser_mm": riser_mm,
		"caster_riser_pass": riser_mm > 0.0,
		"straddle_rub_warning": bool(stackup.get("straddle_rub_warning", false)),
		"stackup_checks": stackup,
		"min_ligament_mm": snappedf(float(_geom.get("min_ligament_mm", 0.0)), 0.01),
		"all_checks_pass": bool(_fit.get("all_checks_pass", false)),
		"hole_count": holes_arr.size(),
		"outer_vertex_count": outer_pts.size(),
		"has_wheel_slots": bool(_geom.get("has_wheel_slots", false)),
		"has_pickup": bool(_geom.get("has_pickup", false)),
		"hole_kind_counts": kind_counts,
		"calibration_bar_mm": CALIBRATION_BAR_MM,
		"hovered_hole_index": _hovered_hole_idx,
		"selected_hole_index": _selected_hole_idx,
		"show_grid": _show_grid,
		"measure_mode": _measure_mode,
		"show_wheel_sweep": _show_wheel_sweep,
		"show_motor_bodies": _show_motor_bodies,
		"show_sizing_box": _show_sizing_box,
		"measurement": get_measurement(),
		"tolerance_checks": tol_checks,
		"canvas_global_rect": [
			snappedf(canvas_g.position.x, 0.1),
			snappedf(canvas_g.position.y, 0.1),
			snappedf(canvas_g.size.x, 0.1),
			snappedf(canvas_g.size.y, 0.1),
		],
		"viewport_size": [snappedf(vp_sz.x, 0.1), snappedf(vp_sz.y, 0.1)],
		"sample_hole_index": sample_idx,
		"sample_hole_global_pos": sample_hole_global,
		"sample_hole_b_index": sample_b_idx,
		"sample_hole_b_global_pos": sample_hole_b_global,
		"synthetic_notice": SYNTHETIC_NOTICE,
	}


func get_hole_local_position(idx: int) -> Vector2:
	var holes_arr: Array = _geom.get("holes", []) as Array
	if idx < 0 or idx >= holes_arr.size():
		return Vector2(-1.0, -1.0)
	var hd: Dictionary = holes_arr[idx] as Dictionary
	return _mm_to_px(Vector2(float(hd.get("x", 0.0)), float(hd.get("y", 0.0))))


func get_section_anchor_local_position(anchor_id: String, mode_override: String = "") -> Vector2:
	var m := mode_override if not mode_override.is_empty() else _view_mode
	if m == "top":
		return Vector2(-1.0, -1.0)
	var anchors := _get_section_anchors(m)
	for a in anchors:
		if str(a.get("id", "")) == anchor_id:
			return _mm_to_px(Vector2(float(a.get("x", 0.0)), float(a.get("y", 0.0))))
	return Vector2(-1.0, -1.0)


func _mm_to_px(pt_mm: Vector2) -> Vector2:
	return Vector2(
		_last_center_px.x + pt_mm.x * _last_scale_px_per_mm,
		_last_center_px.y - pt_mm.y * _last_scale_px_per_mm
	)


func _hit_test_hole(pos_px: Vector2) -> int:
	var feat_arr: Array = _active_feature_points()
	if feat_arr.is_empty() or _last_scale_px_per_mm <= 1e-4:
		return -1
	var best_idx := -1
	var best_d := INF
	for i in range(feat_arr.size()):
		var hd: Dictionary = feat_arr[i] as Dictionary
		var hp := _mm_to_px(Vector2(float(hd.get("x", 0.0)), float(hd.get("y", 0.0))))
		var hr := maxf(8.5, 0.5 * float(hd.get("d", 3.0)) * _last_scale_px_per_mm + 4.5)
		var d := pos_px.distance_to(hp)
		if d <= hr and d < best_d:
			best_d = d
			best_idx = i
	return best_idx


func _recompute_canvas_transform() -> void:
	var w := size.x
	var h := size.y
	if w < 140.0 or h < 140.0 or _geom.is_empty() or _fit.is_empty():
		return
	var c := _geom.get("config", null) as RobotConfig
	var stack_d: Dictionary = _fit.get("stack", {}) as Dictionary
	var lat_d: Dictionary = _fit.get("lateral", {}) as Dictionary
	var hdr_h := 19.0
	var footer_h := 56.0
	var legend_h := 14.0
	var canvas_rect := Rect2(
		Vector2(5.0, hdr_h + 4.0),
		Vector2(maxf(80.0, w - 10.0), maxf(80.0, h - hdr_h - footer_h - legend_h - 10.0))
	)
	_last_canvas_rect = canvas_rect
	var length_mm := maxf(40.0, float(_geom.get("length_mm", 254.0)))
	var width_mm := maxf(40.0, float(_geom.get("width_mm", 254.0)))
	var track_mm := float(lat_d.get("track_mm", 190.0))
	var wheel_w_mm := c.wheel_width_mm if c != null else 13.5
	var wheel_d_mm := float(stack_d.get("wheel_diameter_mm", 80.0))
	if _view_mode == "top":
		var ref_x_mm := maxf(length_mm, SIZING_BOX_MM) if _show_sizing_box else length_mm
		var ref_y_mm := maxf(width_mm, SIZING_BOX_MM) if _show_sizing_box else width_mm
		var span_x_mm := maxf(ref_x_mm, wheel_d_mm + 10.0) + 34.0
		var span_y_mm := maxf(ref_y_mm, track_mm + wheel_w_mm + 6.0) + 46.0
		var avail_w := maxf(40.0, canvas_rect.size.x - 16.0)
		var avail_h := maxf(40.0, canvas_rect.size.y - 26.0)
		_last_scale_px_per_mm = minf(avail_w / span_x_mm, avail_h / span_y_mm)
		_last_center_px = Vector2(
			canvas_rect.position.x + canvas_rect.size.x * 0.5,
			canvas_rect.position.y + (canvas_rect.size.y - 16.0) * 0.5 + 3.0
		)
	else:
		var gates: Dictionary = _geom.get("gates", {}) as Dictionary
		var h_max_mm := maxf(215.0, float(gates.get("overall_height_in", 8.2)) * 25.4 + 16.0)
		if _show_sizing_box:
			h_max_mm = maxf(h_max_mm, START_CUBE_MM + 12.0)
		var horiz_mm := maxf(length_mm + 64.0, START_CUBE_MM + 24.0 if _show_sizing_box else length_mm + 52.0)
		if _view_mode == "axle":
			horiz_mm = maxf(maxf(width_mm, track_mm + wheel_w_mm) + 52.0, START_CUBE_MM + 20.0 if _show_sizing_box else 280.0)
		var avail_w := maxf(40.0, canvas_rect.size.x - 16.0)
		var avail_h := maxf(40.0, canvas_rect.size.y - 34.0)
		_last_scale_px_per_mm = minf(avail_w / horiz_mm, avail_h / (h_max_mm + 12.0))
		_last_center_px = Vector2(
			canvas_rect.position.x + canvas_rect.size.x * 0.5,
			canvas_rect.end.y - 22.0
		)


func _compute_stackup_checks() -> Dictionary:
	var c := _geom.get("config", null) as RobotConfig
	var gates: Dictionary = _geom.get("gates", {}) as Dictionary
	var deck_d: Dictionary = _fit.get("deck", {}) as Dictionary
	var stack_d: Dictionary = _fit.get("stack", {}) as Dictionary
	var lat_d: Dictionary = _fit.get("lateral", {}) as Dictionary
	var length_mm := maxf(40.0, float(_geom.get("length_mm", 254.0)))
	var width_mm := maxf(40.0, float(_geom.get("width_mm", 254.0)))
	var track_mm := float(lat_d.get("track_mm", c.track_mm if c != null else 190.0))
	var wheel_d_mm := float(stack_d.get("wheel_diameter_mm", c.wheel_diameter_mm if c != null else 80.0))
	var wheel_axle_mm := 0.5 * wheel_d_mm
	var thickness_mm := float(deck_d.get("thickness_mm", 5.0))
	var deck_top_mm := float(deck_d.get("top_above_floor_mm", wheel_axle_mm - 11.4))
	var deck_bottom_mm := float(deck_d.get("bottom_above_floor_mm", deck_top_mm - thickness_mm))
	var caster_riser_mm := float(stack_d.get("caster_riser_mm", deck_bottom_mm - CASTER_MOUNT_Z_MM))
	var mech_id := c.mechanism_id if c != null else "fork_and_54mm_gate"
	var has_pickup := c.has_pickup if c != null else true
	var front_skirt_mm := deck_bottom_mm
	if has_pickup:
		front_skirt_mm = WEDGE_TOE_MM if mech_id == "beveled_wedge_roller_scoop" else FRONT_SKIRT_MM
	var pit_clr_mm := front_skirt_mm - _pit_rail_height_mm
	var div_1x1_clr_mm := deck_bottom_mm - DIVIDER_1X1_HEIGHT_MM
	var div_1x2_clr_mm := deck_bottom_mm - DIVIDER_1X2_HEIGHT_MM
	var active_div_clr_mm := deck_bottom_mm - _divider_height_mm
	var rub_1x1 := div_1x1_clr_mm < -1e-6
	var rub_1x2 := div_1x2_clr_mm < -1e-6
	var rub_warn := rub_1x1 or (active_div_clr_mm < -1e-6)
	var shaft_l_mm := c.motor_shaft_l_mm if c != null else PUBLISHED_D_SHAFT_MM
	var hub_off_mm := c.hub_offset_mm if c != null else 21.1
	var shaft_margin_mm := shaft_l_mm - hub_off_mm
	var com_v: Variant = gates.get("com_local_m", Vector3(0.01, 0.045, 0.0))
	var com_m: Vector3 = com_v as Vector3 if (com_v is Vector3) else Vector3(0.01, 0.045, 0.0)
	var com_x_mm := com_m.x * 1000.0
	var com_z_mm := maxf(5.0, com_m.y * 1000.0)
	var half_l_mm := 0.5 * length_mm
	var half_track_mm := 0.5 * track_mm
	var tip_front_deg := rad_to_deg(atan2(maxf(5.0, half_l_mm - com_x_mm), com_z_mm))
	var tip_rear_deg := rad_to_deg(atan2(maxf(5.0, half_l_mm + com_x_mm), com_z_mm))
	var tip_lat_deg := rad_to_deg(atan2(maxf(5.0, half_track_mm), com_z_mm))
	return {
		"wheel_axle_mm": snappedf(wheel_axle_mm, 0.01),
		"wheel_diameter_mm": snappedf(wheel_d_mm, 0.01),
		"deck_top_mm": snappedf(deck_top_mm, 0.01),
		"deck_bottom_mm": snappedf(deck_bottom_mm, 0.01),
		"deck_thickness_mm": snappedf(thickness_mm, 0.01),
		"caster_riser_mm": snappedf(caster_riser_mm, 0.001),
		"caster_riser_pass": caster_riser_mm > 0.0,
		"front_skirt_mm": snappedf(front_skirt_mm, 0.01),
		"pit_rail_height_mm": snappedf(_pit_rail_height_mm, 0.01),
		"pit_rail_clearance_mm": snappedf(pit_clr_mm, 0.01),
		"pit_rail_pass": pit_clr_mm >= 0.0,
		"divider_1x1_height_mm": DIVIDER_1X1_HEIGHT_MM,
		"divider_1x2_height_mm": DIVIDER_1X2_HEIGHT_MM,
		"divider_1x1_clearance_mm": snappedf(div_1x1_clr_mm, 0.01),
		"divider_1x2_clearance_mm": snappedf(div_1x2_clr_mm, 0.01),
		"active_divider_height_mm": snappedf(_divider_height_mm, 0.01),
		"active_divider_clearance_mm": snappedf(active_div_clr_mm, 0.01),
		"straddle_rub_1x1": rub_1x1,
		"straddle_rub_1x2": rub_1x2,
		"straddle_rub_warning": rub_warn,
		"motor_shaft_l_mm": snappedf(shaft_l_mm, 0.01),
		"historical_shaft_l_mm": HISTORICAL_D_SHAFT_MM,
		"hub_offset_mm": snappedf(hub_off_mm, 0.01),
		"shaft_engagement_margin_mm": snappedf(shaft_margin_mm, 0.01),
		"motor_hub_conflict": bool(gates.get("motor_hub_conflict", false)),
		"d_shaft_conflict_note": str(gates.get("d_shaft_conflict_note", "")),
		"com_x_mm": snappedf(com_x_mm, 0.1),
		"com_z_mm": snappedf(com_z_mm, 0.1),
		"tip_angle_front_deg": snappedf(tip_front_deg, 0.1),
		"tip_angle_rear_deg": snappedf(tip_rear_deg, 0.1),
		"tip_angle_lat_deg": snappedf(tip_lat_deg, 0.1),
		"envelope_10in_mm": SIZING_BOX_MM,
		"envelope_12in_mm": START_CUBE_MM,
		"r01_max_start_cube_12in_pass": bool(gates.get("r01_max_start_cube_12in_pass", false)),
		"r01_min_base_10x10x3_status": str(gates.get("r01_min_base_10x10x3_status", "PASS")),
	}


func _get_section_anchors(view_m: String) -> Array:
	var st := _compute_stackup_checks()
	var length_mm := maxf(40.0, float(_geom.get("length_mm", 254.0)))
	var half_l := 0.5 * length_mm
	var c := _geom.get("config", null) as RobotConfig
	var track_mm := c.track_mm if c != null else 190.0
	var half_track := 0.5 * track_mm
	var rear_caster_x := -minf(half_l - 22.0, 84.0)
	var axle_z := float(st["wheel_axle_mm"])
	var deck_top_z := float(st["deck_top_mm"])
	var deck_bot_z := float(st["deck_bottom_mm"])
	var skirt_z := float(st["front_skirt_mm"])
	var rail_z := float(st["pit_rail_height_mm"])
	var com_x := float(st["com_x_mm"])
	var com_z := float(st["com_z_mm"])
	if view_m == "side":
		return [
			{"id": "floor_datum", "x": 0.0, "y": 0.0, "d": 5.0, "kind": "skid", "label": "Floor Datum Z=0"},
			{"id": "wheel_axle", "x": 0.0, "y": axle_z, "d": 6.0, "kind": "motor", "label": "Wheel Axle %.1fmm" % axle_z},
			{"id": "deck_top", "x": 0.0, "y": deck_top_z, "d": 5.0, "kind": "pico", "label": "Deck Top %.1fmm" % deck_top_z},
			{"id": "deck_bottom", "x": 0.0, "y": deck_bot_z, "d": 5.0, "kind": "battery", "label": "Under-Deck %.1fmm" % deck_bot_z},
			{"id": "divider_1x1", "x": -18.0, "y": DIVIDER_1X1_HEIGHT_MM, "d": 5.0, "kind": "estop", "label": "1x1 Divider 25.4mm"},
			{"id": "divider_1x2", "x": 18.0, "y": DIVIDER_1X2_HEIGHT_MM, "d": 5.0, "kind": "estop", "label": "1x2 Divider 38.1mm"},
			{"id": "pit_rail", "x": half_l + 8.0, "y": rail_z, "d": 5.0, "kind": "skid", "label": "Pit Rail %.1fmm" % rail_z},
			{"id": "front_skirt", "x": half_l - 6.0, "y": skirt_z, "d": 5.0, "kind": "caster", "label": "Front Skirt %.1fmm" % skirt_z},
			{"id": "caster_mount", "x": rear_caster_x, "y": CASTER_MOUNT_Z_MM, "d": 5.0, "kind": "caster", "label": "Caster Base 16.7mm"},
			{"id": "com", "x": com_x, "y": com_z, "d": 6.0, "kind": "pico", "label": "CoM (%.1f, %.1f)" % [com_x, com_z]},
		]
	var hub_x := half_track - float(st["hub_offset_mm"])
	var shaft_tip_x := hub_x + float(st["motor_shaft_l_mm"])
	return [
		{"id": "floor_datum", "x": 0.0, "y": 0.0, "d": 5.0, "kind": "skid", "label": "Floor Datum Z=0"},
		{"id": "wheel_axle_l", "x": -half_track, "y": axle_z, "d": 6.0, "kind": "motor", "label": "L Wheel Axle %.1fmm" % axle_z},
		{"id": "wheel_axle_r", "x": half_track, "y": axle_z, "d": 6.0, "kind": "motor", "label": "R Wheel Axle %.1fmm" % axle_z},
		{"id": "deck_top", "x": 0.0, "y": deck_top_z, "d": 5.0, "kind": "pico", "label": "Deck Top %.1fmm" % deck_top_z},
		{"id": "deck_bottom", "x": 0.0, "y": deck_bot_z, "d": 5.0, "kind": "battery", "label": "Under-Deck %.1fmm" % deck_bot_z},
		{"id": "divider_1x1", "x": -12.7, "y": DIVIDER_1X1_HEIGHT_MM, "d": 5.0, "kind": "estop", "label": "1x1 Divider 25.4mm"},
		{"id": "divider_1x2", "x": 12.7, "y": DIVIDER_1X2_HEIGHT_MM, "d": 5.0, "kind": "estop", "label": "1x2 Divider 38.1mm"},
		{"id": "hub_face", "x": hub_x, "y": axle_z, "d": 5.0, "kind": "skid", "label": "Hub Offset %.1fmm" % float(st["hub_offset_mm"])},
		{"id": "dshaft_tip", "x": shaft_tip_x, "y": axle_z, "d": 5.0, "kind": "estop", "label": "D-Shaft %.0fmm" % float(st["motor_shaft_l_mm"])},
		{"id": "com", "x": 0.0, "y": com_z, "d": 6.0, "kind": "pico", "label": "CoM Z=%.1fmm" % com_z},
	]


func _draw() -> void:
	var w := size.x
	var h := size.y
	if w < 140.0 or h < 140.0:
		return
	if _geom.is_empty() or _fit.is_empty():
		update_from_config(RobotConfig.default_config(null))

	var c := _geom.get("config", null) as RobotConfig
	var gates: Dictionary = _geom.get("gates", {}) as Dictionary
	var deck_d: Dictionary = _fit.get("deck", {}) as Dictionary
	var stack_d: Dictionary = _fit.get("stack", {}) as Dictionary
	var lat_d: Dictionary = _fit.get("lateral", {}) as Dictionary
	var all_pass := bool(_fit.get("all_checks_pass", false))
	var border_col := COL_PASS if all_pass else COL_WARN

	draw_rect(Rect2(Vector2.ZERO, size), COL_BG, true)
	draw_rect(Rect2(Vector2.ZERO, size), border_col, false, 1.2)

	var font := ThemeDB.fallback_font
	var hdr_h := 19.0
	draw_rect(Rect2(Vector2(1.0, 1.0), Vector2(w - 2.0, hdr_h)), COL_PANEL, true)
	draw_line(Vector2(1.0, hdr_h + 1.0), Vector2(w - 1.0, hdr_h + 1.0), COL_BORDER, 1.0)

	if font != null:
		var cid := str(_fit.get("chassis_id", "deck"))
		var mode_tag := "TOP X-Y" if _view_mode == "top" else ("SIDE X-Z" if _view_mode == "side" else "AXLE Y-Z")
		draw_string(font, Vector2(6.0, 13.5), "2D CAD %s · %s" % [mode_tag, cid], HORIZONTAL_ALIGNMENT_LEFT, w - 76.0, 9, COL_TEXT)
		var badge_w := 58.0
		var brect := Rect2(Vector2(w - badge_w - 5.0, 3.0), Vector2(badge_w, 13.5))
		var bcol := COL_PASS if all_pass else COL_WARN
		draw_rect(brect, Color(bcol.r, bcol.g, bcol.b, 0.20), true)
		draw_rect(brect, bcol, false, 1.0)
		draw_string(font, Vector2(brect.position.x + 2.0, 13.0), "FIT PASS" if all_pass else "FIT WARN", HORIZONTAL_ALIGNMENT_CENTER, badge_w - 4.0, 8, bcol)

	_recompute_canvas_transform()
	var footer_h := 56.0
	var legend_h := 14.0
	var canvas_rect := _last_canvas_rect
	draw_rect(canvas_rect, Color(0.025, 0.045, 0.078, 0.98), true)
	draw_rect(canvas_rect, COL_BORDER, false, 1.0)

	var length_mm := maxf(40.0, float(_geom.get("length_mm", 254.0)))
	var width_mm := maxf(40.0, float(_geom.get("width_mm", 254.0)))
	var track_mm := float(lat_d.get("track_mm", 190.0))
	var wheel_w_mm := c.wheel_width_mm if c != null else 13.5
	var wheel_d_mm := float(stack_d.get("wheel_diameter_mm", 80.0))

	# 20 mm engineering blueprint grid
	if _show_grid and _last_scale_px_per_mm > 0.12:
		var step_mm := 20.0
		var max_gx := int(ceilf((canvas_rect.size.x * 0.5) / (step_mm * _last_scale_px_per_mm)))
		for gx in range(-max_gx, max_gx + 1):
			var px := _last_center_px.x + float(gx) * step_mm * _last_scale_px_per_mm
			if px > canvas_rect.position.x + 1.0 and px < canvas_rect.end.x - 1.0:
				draw_line(Vector2(px, canvas_rect.position.y + 1.0), Vector2(px, canvas_rect.end.y - 1.0), COL_GRID, 1.0)
		if _view_mode == "top":
			var max_gy := int(ceilf((canvas_rect.size.y * 0.5) / (step_mm * _last_scale_px_per_mm)))
			for gy in range(-max_gy, max_gy + 1):
				var py := _last_center_px.y + float(gy) * step_mm * _last_scale_px_per_mm
				if py > canvas_rect.position.y + 1.0 and py < canvas_rect.end.y - 1.0:
					draw_line(Vector2(canvas_rect.position.x + 1.0, py), Vector2(canvas_rect.end.x - 1.0, py), COL_GRID, 1.0)
		else:
			var max_gz := int(ceilf((_last_center_px.y - canvas_rect.position.y) / (step_mm * _last_scale_px_per_mm)))
			for gz in range(0, max_gz + 1):
				var py_z := _last_center_px.y - float(gz) * step_mm * _last_scale_px_per_mm
				if py_z > canvas_rect.position.y + 1.0 and py_z < canvas_rect.end.y - 1.0:
					draw_line(Vector2(canvas_rect.position.x + 1.0, py_z), Vector2(canvas_rect.end.x - 1.0, py_z), COL_GRID, 1.0)

	var active_hole := _hovered_hole_idx if _hovered_hole_idx >= 0 else _selected_hole_idx
	var holes_arr: Array = _geom.get("holes", []) as Array
	var stackup := _compute_stackup_checks()
	var section_anchors := _get_section_anchors(_view_mode) if _view_mode != "top" else []

	if _view_mode == "top":
		# Dashed X & Y centerlines
		var cl_x0 := maxf(canvas_rect.position.x + 4.0, _mm_to_px(Vector2(-0.5 * length_mm - 12.0, 0.0)).x)
		var cl_x1 := minf(canvas_rect.end.x - 4.0, _mm_to_px(Vector2(0.5 * length_mm + 12.0, 0.0)).x)
		var cl_y0 := maxf(canvas_rect.position.y + 4.0, _mm_to_px(Vector2(0.0, 0.5 * maxf(width_mm, track_mm + wheel_w_mm) + 10.0)).y)
		var cl_y1 := minf(canvas_rect.end.y - 16.0, _mm_to_px(Vector2(0.0, -0.5 * maxf(width_mm, track_mm + wheel_w_mm) - 10.0)).y)
		draw_dashed_line(Vector2(cl_x0, _last_center_px.y), Vector2(cl_x1, _last_center_px.y), COL_CENTERLINE, 1.0, 4.0)
		draw_dashed_line(Vector2(_last_center_px.x, cl_y0), Vector2(_last_center_px.x, cl_y1), COL_CENTERLINE, 1.0, 4.0)

		# Optional 254 mm (10.0 in) competition sizing-box boundary overlay
		if _show_sizing_box:
			var box_ok_ov := bool(gates.get("sizing_box_pass", false))
			var sb_col := Color(COL_PASS.r, COL_PASS.g, COL_PASS.b, 0.85) if box_ok_ov else Color(COL_FAIL.r, COL_FAIL.g, COL_FAIL.b, 0.92)
			var hb_mm := 0.5 * SIZING_BOX_MM
			var s_tl := _mm_to_px(Vector2(-hb_mm, hb_mm))
			var s_tr := _mm_to_px(Vector2(hb_mm, hb_mm))
			var s_br := _mm_to_px(Vector2(hb_mm, -hb_mm))
			var s_bl := _mm_to_px(Vector2(-hb_mm, -hb_mm))
			draw_dashed_line(s_tl, s_tr, sb_col, 1.3, 5.0)
			draw_dashed_line(s_tr, s_br, sb_col, 1.3, 5.0)
			draw_dashed_line(s_br, s_bl, sb_col, 1.3, 5.0)
			draw_dashed_line(s_bl, s_tl, sb_col, 1.3, 5.0)
			if font != null:
				draw_string(font, Vector2(minf(canvas_rect.end.x - 62.0, s_br.x - 56.0), minf(canvas_rect.end.y - 4.0, s_br.y - 3.0)), "254mm BOX", HORIZONTAL_ALIGNMENT_RIGHT, 58.0, 8, sb_col)

		# Live drive wheel footprints & sweep clearance envelopes at ±track/2
		if _show_wheel_sweep:
			var half_track := 0.5 * track_mm
			var half_wd := 0.5 * wheel_d_mm
			var half_ww := 0.5 * wheel_w_mm
			for side_sign: float in [-1.0, 1.0]:
				var wy_top: float = side_sign * half_track + half_ww
				var wy_bot: float = side_sign * half_track - half_ww
				var w_tl := _mm_to_px(Vector2(-half_wd, wy_top))
				var w_br := _mm_to_px(Vector2(half_wd, wy_bot))
				var w_rect := Rect2(w_tl, w_br - w_tl)
				draw_rect(w_rect, COL_WHEEL_FILL, true)
				draw_rect(w_rect, COL_WHEEL_STROKE, false, 1.0)
				# Wheel sweep + slot clearance envelope (+5 mm radial, +3 mm lateral)
				var sw_tl := _mm_to_px(Vector2(-(half_wd + 5.0), wy_top + 3.0))
				var sw_tr := _mm_to_px(Vector2(half_wd + 5.0, wy_top + 3.0))
				var sw_br := _mm_to_px(Vector2(half_wd + 5.0, wy_bot - 3.0))
				var sw_bl := _mm_to_px(Vector2(-(half_wd + 5.0), wy_bot - 3.0))
				draw_dashed_line(sw_tl, sw_tr, COL_SWEEP_STROKE, 1.0, 3.0)
				draw_dashed_line(sw_tr, sw_br, COL_SWEEP_STROKE, 1.0, 3.0)
				draw_dashed_line(sw_br, sw_bl, COL_SWEEP_STROKE, 1.0, 3.0)
				draw_dashed_line(sw_bl, sw_tl, COL_SWEEP_STROKE, 1.0, 3.0)

		# Front recessed-intake pocket cutout guide (when pickup mechanism enabled)
		if bool(_geom.get("has_pickup", false)):
			var pk_x0 := float(_geom.get("pocket_back_x", 16.0))
			var pk_hw := float(_geom.get("pocket_half_w", 52.0))
			var pk_x1 := float(_geom.get("half_l", 127.0))
			if bool(_geom.get("is_round", false)):
				var deck_r := minf(float(_geom.get("half_l", 107.95)), float(_geom.get("half_w", 107.95)))
				var ang_p := asin(minf(0.85, pk_hw / maxf(1.0, deck_r)))
				pk_x1 = maxf(pk_x0 + 1.0, deck_r * cos(ang_p))
			var p_tl := _mm_to_px(Vector2(pk_x0, pk_hw))
			var p_tr := _mm_to_px(Vector2(pk_x1, pk_hw))
			var p_br := _mm_to_px(Vector2(pk_x1, -pk_hw))
			var p_bl := _mm_to_px(Vector2(pk_x0, -pk_hw))
			draw_dashed_line(p_tl, p_tr, COL_INTAKE_STROKE, 1.1, 3.0)
			draw_dashed_line(p_tr, p_br, COL_INTAKE_STROKE, 1.1, 3.0)
			draw_dashed_line(p_br, p_bl, COL_INTAKE_STROKE, 1.1, 3.0)
			draw_dashed_line(p_bl, p_tl, COL_INTAKE_STROKE, 1.1, 3.0)

		# Parametric outer deck contour (triangulated fill + crisp outline)
		var raw_outer: Array = _geom.get("outer_pts", []) as Array
		if raw_outer.size() >= 3:
			var poly_px := PackedVector2Array()
			for pt_v in raw_outer:
				if pt_v is Vector2:
					poly_px.append(_mm_to_px(pt_v as Vector2))
			if poly_px.size() >= 3:
				var tris := Geometry2D.triangulate_polygon(poly_px)
				var t_idx := 0
				while t_idx + 2 < tris.size():
					var tri_pts := PackedVector2Array([
						poly_px[tris[t_idx]],
						poly_px[tris[t_idx + 1]],
						poly_px[tris[t_idx + 2]],
					])
					draw_colored_polygon(tri_pts, COL_DECK_FILL)
					t_idx += 3
				var closed := poly_px.duplicate()
				closed.append(poly_px[0])
				draw_polyline(closed, COL_DECK_STROKE, 1.6, true)

		# Optional physical gearmotor body envelopes & inboard motor-gap caliper
		if _show_motor_bodies:
			var m_bodies: Array = _geom.get("motor_bodies", []) as Array
			var gap_pass_m := bool(gates.get("motor_gap_pass", false))
			var m_fill := COL_MOTOR_FILL if gap_pass_m else Color(COL_FAIL.r, COL_FAIL.g, COL_FAIL.b, 0.25)
			var m_stroke := COL_MOTOR_STROKE if gap_pass_m else COL_FAIL
			for mb_v in m_bodies:
				if mb_v is Dictionary:
					var mbd: Dictionary = mb_v as Dictionary
					var m_tl := _mm_to_px(Vector2(float(mbd.get("x0", -18.5)), float(mbd.get("y1", 30.0))))
					var m_br := _mm_to_px(Vector2(float(mbd.get("x1", 18.5)), float(mbd.get("y0", 5.0))))
					var m_rect := Rect2(m_tl, m_br - m_tl)
					draw_rect(m_rect, m_fill, true)
					draw_rect(m_rect, m_stroke, false, 1.2)
			var gap_v := float(lat_d.get("motor_gap_mm", 0.0))
			var g_col := COL_PASS if gap_pass_m else COL_FAIL
			var g_half := 0.5 * absf(gap_v)
			var gp0 := _mm_to_px(Vector2(0.0, g_half))
			var gp1 := _mm_to_px(Vector2(0.0, -g_half))
			draw_line(gp0, gp1, g_col, 1.6)
			draw_line(gp0 - Vector2(4.0, 0.0), gp0 + Vector2(4.0, 0.0), g_col, 1.2)
			draw_line(gp1 - Vector2(4.0, 0.0), gp1 + Vector2(4.0, 0.0), g_col, 1.2)
			if font != null:
				var motor_half_d_mm := 0.5 * (c.motor_d_mm if c != null else 37.0)
				var gap_lbl_x := minf(canvas_rect.end.x - 60.0, _mm_to_px(Vector2(motor_half_d_mm + 4.0, 0.0)).x)
				draw_string(font, Vector2(gap_lbl_x, _last_center_px.y + 3.0), "Gap %.1fmm" % gap_v, HORIZONTAL_ALIGNMENT_LEFT, 58.0, 8, g_col)

		# Color-coded mounting & E-stop holes
		for i in range(holes_arr.size()):
			var hd: Dictionary = holes_arr[i] as Dictionary
			var hp := _mm_to_px(Vector2(float(hd.get("x", 0.0)), float(hd.get("y", 0.0))))
			var d_mm := float(hd.get("d", 3.0))
			var kind := str(hd.get("kind", "motor"))
			var hcol: Color = HOLE_COLORS.get(kind, COL_DECK_STROKE) as Color
			var r_px := maxf(2.2, 0.5 * d_mm * _last_scale_px_per_mm)
			draw_circle(hp, r_px, Color(0.02, 0.04, 0.07, 0.95))
			draw_arc(hp, r_px, 0.0, TAU, 18, hcol, 1.6 if kind == "estop" else 1.2, true)
			if kind == "estop":
				draw_arc(hp, r_px + 2.0, 0.0, TAU, 18, Color(hcol.r, hcol.g, hcol.b, 0.45), 1.0, true)
			var ch := maxf(2.5, r_px + 1.8)
			draw_line(hp - Vector2(ch, 0.0), hp + Vector2(ch, 0.0), Color(hcol.r, hcol.g, hcol.b, 0.60), 0.8)
			draw_line(hp - Vector2(0.0, ch), hp + Vector2(0.0, ch), Color(hcol.r, hcol.g, hcol.b, 0.60), 0.8)
			if i == active_hole:
				draw_arc(hp, r_px + 4.2, 0.0, TAU, 20, Color(1.0, 1.0, 1.0, 0.95), 1.4, true)
	elif _view_mode == "side":
		_draw_side_elevation(canvas_rect, stackup, section_anchors, active_hole, font)
	else:
		_draw_axle_section(canvas_rect, stackup, section_anchors, active_hole, font)

	# Wave 80: Interactive click-to-measure dimension line & ligament callout (mm)
	if not _meas_a.is_empty():
		var a_mm := Vector2(float(_meas_a.get("x_mm", 0.0)), float(_meas_a.get("y_mm", 0.0)))
		var a_px := _mm_to_px(a_mm)
		draw_arc(a_px, 5.0, 0.0, TAU, 16, COL_MEASURE, 1.5, true)
		var has_end := not _meas_b.is_empty()
		var b_mm := Vector2(float(_meas_b.get("x_mm", 0.0)), float(_meas_b.get("y_mm", 0.0))) if has_end else _hover_canvas_mm
		if has_end or (_measure_mode and _hover_in_canvas):
			var b_px := _mm_to_px(b_mm)
			if has_end:
				draw_line(a_px, b_px, COL_MEASURE, 1.7, true)
				draw_arc(b_px, 5.0, 0.0, TAU, 16, COL_MEASURE, 1.5, true)
			else:
				draw_dashed_line(a_px, b_px, Color(COL_MEASURE.r, COL_MEASURE.g, COL_MEASURE.b, 0.72), 1.2, 4.0)
			if font != null:
				var d_mm := a_mm.distance_to(b_mm)
				var pill_txt := "%.1f mm" % d_mm
				if has_end:
					var md := get_measurement()
					if bool(md.get("has_ligament", false)):
						pill_txt = "D %.1f | Lig %.1f mm" % [float(md.get("center_dist_mm", 0.0)), float(md.get("ligament_mm", 0.0))]
					else:
						pill_txt = "D %.1f mm (dx %.1f, dy %.1f)" % [d_mm, absf(b_mm.x - a_mm.x), absf(b_mm.y - a_mm.y)]
				var mid_px := 0.5 * (a_px + b_px)
				var pw := clampf(float(pill_txt.length()) * 5.2 + 12.0, 56.0, canvas_rect.size.x - 10.0)
				var ph := 13.5
				var px_l := clampf(mid_px.x - 0.5 * pw, canvas_rect.position.x + 4.0, canvas_rect.end.x - pw - 4.0)
				var py_t := clampf(mid_px.y - 18.0, canvas_rect.position.y + 15.0, canvas_rect.end.y - 28.0)
				# Avoid overlapping center motor Gap label and bottom-right 254mm BOX badge
				var gap_avoid := Rect2(Vector2(_last_center_px.x - 10.0, _last_center_px.y - 10.0), Vector2(90.0, 20.0))
				var box_avoid := Rect2(Vector2(canvas_rect.end.x - 74.0, canvas_rect.end.y - 26.0), Vector2(72.0, 24.0))
				var cand := Rect2(Vector2(px_l, py_t), Vector2(pw, ph))
				if (_view_mode == "top" and _show_motor_bodies and cand.intersects(gap_avoid)) or (_show_sizing_box and cand.intersects(box_avoid)):
					var up_y := clampf(_last_center_px.y - 29.0, canvas_rect.position.y + 15.0, canvas_rect.end.y - 28.0)
					var up_rect := Rect2(Vector2(px_l, up_y), Vector2(pw, ph))
					if not (_show_sizing_box and up_rect.intersects(box_avoid)):
						py_t = up_y
					else:
						py_t = clampf(_last_center_px.y + 14.0, canvas_rect.position.y + 15.0, canvas_rect.end.y - 28.0)
						px_l = clampf(canvas_rect.position.x + 6.0, canvas_rect.position.x + 4.0, canvas_rect.end.x - pw - 74.0)
				var prect := Rect2(Vector2(px_l, py_t), Vector2(pw, ph))
				if prect.get_center().distance_to(mid_px) > 14.0:
					draw_dashed_line(mid_px, Vector2(clampf(mid_px.x, prect.position.x + 4.0, prect.end.x - 4.0), prect.end.y if prect.end.y < mid_px.y else prect.position.y), Color(COL_MEASURE.r, COL_MEASURE.g, COL_MEASURE.b, 0.55), 0.9, 3.0)
				draw_rect(prect, Color(0.03, 0.05, 0.09, 0.94), true)
				draw_rect(prect, COL_MEASURE, false, 1.0)
				draw_string(font, Vector2(prect.position.x + 2.0, prect.position.y + 10.2), pill_txt, HORIZONTAL_ALIGNMENT_CENTER, pw - 4.0, 8, COL_MEASURE)

	# Forward direction indicator (+X FWD in Top/Side, +Y LEFT in Axle)
	if font != null:
		var dir_lbl := "FWD +X" if _view_mode != "axle" else "+Y LEFT"
		var dir_y := _last_center_px.y - 4.0 if _view_mode == "top" else (canvas_rect.position.y + 22.0)
		draw_string(font, Vector2(canvas_rect.end.x - 46.0, dir_y), dir_lbl, HORIZONTAL_ALIGNMENT_RIGHT, 42.0, 8, COL_MUTED)

	# True-scale 100 mm calibration bar inside lower canvas (steps to 50 mm only on tiny custom decks)
	var bar_mm := CALIBRATION_BAR_MM
	var bar_px := bar_mm * _last_scale_px_per_mm
	var max_bar_px := maxf(24.0, canvas_rect.size.x - 20.0)
	if bar_px > max_bar_px:
		bar_mm = 50.0
		bar_px = minf(max_bar_px, bar_mm * _last_scale_px_per_mm)
	var bar_y := canvas_rect.end.y - 9.0
	var bar_x0 := canvas_rect.position.x + 10.0
	var bar_x1 := bar_x0 + bar_px
	draw_line(Vector2(bar_x0, bar_y), Vector2(bar_x1, bar_y), COL_TEXT, 1.6)
	draw_line(Vector2(bar_x0, bar_y - 3.5), Vector2(bar_x0, bar_y + 3.5), COL_TEXT, 1.3)
	draw_line(Vector2(bar_x1, bar_y - 3.5), Vector2(bar_x1, bar_y + 3.5), COL_TEXT, 1.3)
	if font != null:
		var bar_lbl := "%d mm" % int(roundf(bar_mm))
		if bar_x1 + 46.0 <= canvas_rect.end.x - 4.0:
			draw_string(font, Vector2(bar_x1 + 5.0, bar_y + 3.0), bar_lbl, HORIZONTAL_ALIGNMENT_LEFT, 48.0, 8, COL_TEXT)
		else:
			draw_string(font, Vector2(bar_x0, bar_y - 5.5), bar_lbl, HORIZONTAL_ALIGNMENT_CENTER, maxf(36.0, bar_px), 8, COL_TEXT)

	# Interactive hover / selection / measure callout in top-left of canvas
	if font != null:
		var m_cur := get_measurement()
		var feat_arr: Array = holes_arr if _view_mode == "top" else section_anchors
		if bool(m_cur.get("active", false)):
			var m_txt := "Meas %s->%s: %.1fmm%s" % [
				str(m_cur.get("label_a", "A")),
				str(m_cur.get("label_b", "B")),
				float(m_cur.get("center_dist_mm", 0.0)),
				(" (Lig %.1fmm)" % float(m_cur.get("ligament_mm", 0.0))) if bool(m_cur.get("has_ligament", false)) else (" (dz %.1f)" % absf(float(m_cur.get("dz_mm", 0.0))) if _view_mode != "top" else ""),
			]
			draw_string(font, Vector2(canvas_rect.position.x + 5.0, canvas_rect.position.y + 11.0), m_txt, HORIZONTAL_ALIGNMENT_LEFT, canvas_rect.size.x - 10.0, 8, COL_MEASURE)
		elif _measure_mode:
			var m_hint := "MEASURE: click 2nd point..." if bool(m_cur.get("has_a", false)) else ("MEASURE: click 2 holes or points (mm)" if _view_mode == "top" else "MEASURE: click 2 clearances/points (mm)")
			draw_string(font, Vector2(canvas_rect.position.x + 5.0, canvas_rect.position.y + 11.0), m_hint, HORIZONTAL_ALIGNMENT_LEFT, canvas_rect.size.x - 10.0, 8, COL_MEASURE)
		elif active_hole >= 0 and active_hole < feat_arr.size():
			var sh: Dictionary = feat_arr[active_hole] as Dictionary
			var sk := str(sh.get("kind", "motor"))
			var scol: Color = HOLE_COLORS.get(sk, COL_TEXT) as Color
			var info_txt := ("%s Ø%.1fmm (%.1f, %.1f)" % [
				str(sh.get("label", sk)),
				float(sh.get("d", 0.0)),
				float(sh.get("x", 0.0)),
				float(sh.get("y", 0.0)),
			]) if _view_mode == "top" else ("%s (%.1f, Z=%.1fmm)" % [
				str(sh.get("label", sk)),
				float(sh.get("x", 0.0)),
				float(sh.get("y", 0.0)),
			])
			draw_string(font, Vector2(canvas_rect.position.x + 5.0, canvas_rect.position.y + 11.0), info_txt, HORIZONTAL_ALIGNMENT_LEFT, canvas_rect.size.x - 10.0, 8, scol)
		else:
			var hint_txt := ("Hover hole to inspect · Click grid %s" % ("ON" if _show_grid else "OFF")) if _view_mode == "top" else ("Hover datum to inspect · Rub %s" % ("WARN" if bool(stackup.get("straddle_rub_warning", false)) else "OK"))
			draw_string(font, Vector2(canvas_rect.position.x + 5.0, canvas_rect.position.y + 11.0), hint_txt, HORIZONTAL_ALIGNMENT_LEFT, canvas_rect.size.x - 10.0, 8, COL_WARN if (_view_mode != "top" and bool(stackup.get("straddle_rub_warning", false))) else COL_MUTED)

	# Color-coded hole legend strip (or Stack-Up legend strip in Side/Axle views)
	var leg_y := canvas_rect.end.y + 10.5
	if font != null:
		if _view_mode == "top":
			var leg_step := (w - 14.0) / float(LEGEND_ITEMS.size())
			for li in range(LEGEND_ITEMS.size()):
				var item: Array = LEGEND_ITEMS[li]
				var lk := str(item[0])
				var ltxt := str(item[1])
				var lcol: Color = HOLE_COLORS.get(lk, COL_TEXT) as Color
				var lx := 8.0 + float(li) * leg_step
				draw_circle(Vector2(lx + 3.0, leg_y - 3.0), 2.8, lcol)
				draw_string(font, Vector2(lx + 8.0, leg_y), ltxt, HORIZONTAL_ALIGNMENT_LEFT, leg_step - 9.0, 8, COL_MUTED)
		else:
			var rub_on := bool(stackup.get("straddle_rub_warning", false))
			var sec_items := [
				[COL_DECK_STROKE, "Deck %.1f" % float(stackup["deck_top_mm"])],
				[COL_WHEEL_STROKE, "Axle %.1f" % float(stackup["wheel_axle_mm"])],
				[COL_FAIL if rub_on else COL_PASS, "Div 25.4/38.1"],
				[COL_INTAKE_STROKE, "Rail %.0f" % float(stackup["pit_rail_height_mm"])],
				[COL_MEASURE, "CoM Cone"],
			]
			var s_step := (w - 14.0) / float(sec_items.size())
			for si in range(sec_items.size()):
				var s_it: Array = sec_items[si]
				var lx := 8.0 + float(si) * s_step
				draw_circle(Vector2(lx + 3.0, leg_y - 3.0), 2.8, s_it[0] as Color)
				draw_string(font, Vector2(lx + 8.0, leg_y), str(s_it[1]), HORIZONTAL_ALIGNMENT_LEFT, s_step - 9.0, 8, COL_MUTED)

	# Live fit metrics footer
	var fy := canvas_rect.end.y + legend_h + 4.0
	var frect := Rect2(Vector2(5.0, fy), Vector2(w - 10.0, h - fy - 4.0))
	draw_rect(frect, COL_PANEL, true)
	draw_rect(frect, COL_BORDER, false, 1.0)

	if font != null:
		var riser_mm := float(stack_d.get("caster_riser_mm", 0.0))
		var riser_ok := riser_mm > 0.0
		var gap_mm := float(lat_d.get("motor_gap_mm", 0.0))
		var gap_ok := bool(gates.get("motor_gap_pass", false))
		var box_ok := bool(gates.get("sizing_box_pass", false))
		var min_lig := float(_geom.get("min_ligament_mm", 0.0))

		var tol: Dictionary = _geom.get("tolerance_checks", {}) as Dictionary if (_geom.get("tolerance_checks", null) is Dictionary) else {}
		var edge_lig := float(tol.get("edge_ligament_mm", min_lig))
		var hole_lig := float(tol.get("hole_ligament_mm", min_lig))
		var slot_clr := float(tol.get("wheel_slot_clearance_mm", 0.0))
		var tol_stat := str(tol.get("overall_status", "PASS" if all_pass else "WARN"))

		var fw := frect.size.x - 10.0
		if _view_mode == "top":
			var line1 := "Deck %.1fx%.1fx%.1fmm · Track %.1fmm · Riser %.2fmm%s" % [
				float(deck_d.get("width_mm", width_mm)),
				float(deck_d.get("length_mm", length_mm)),
				float(deck_d.get("thickness_mm", 5.0)),
				track_mm,
				riser_mm,
				"" if riser_ok else " (LOW)",
			]
			var line2 := "Tol[%s]: Edge %.1f · Hole %.1f · Slot %.1f · Gap %.1f(%s) · 10\":%s" % [
				tol_stat,
				edge_lig,
				hole_lig,
				slot_clr,
				gap_mm,
				"OK" if gap_ok else "LOW",
				"PASS" if box_ok else "FAIL",
			]
			draw_string(font, Vector2(frect.position.x + 5.0, frect.position.y + 12.0), line1, HORIZONTAL_ALIGNMENT_LEFT, fw, 9, COL_TEXT if riser_ok else COL_WARN)
			draw_string(font, Vector2(frect.position.x + 5.0, frect.position.y + 26.0), line2, HORIZONTAL_ALIGNMENT_LEFT, fw, 8, COL_PASS if (all_pass and tol_stat == "PASS") else COL_WARN)
			draw_string(font, Vector2(frect.position.x + 5.0, frect.position.y + 41.0), SYNTHETIC_NOTICE, HORIZONTAL_ALIGNMENT_LEFT, fw, 8, Color(COL_WARN.r, COL_WARN.g, COL_WARN.b, 0.86))
		else:
			var rub_warn := bool(stackup.get("straddle_rub_warning", false))
			var line1_s := "Axle %.1fmm · Deck %.1f/%.1fmm · Riser %.3fmm · RailClr %+.1fmm" % [
				float(stackup["wheel_axle_mm"]),
				float(stackup["deck_top_mm"]),
				float(stackup["deck_bottom_mm"]),
				float(stackup["caster_riser_mm"]),
				float(stackup["pit_rail_clearance_mm"]),
			]
			var line2_s := "DivClr 1x1:%+.1f 1x2:%+.1f (%s) · Shaft %.0f/22 vs Hub %.1f · Tip %.0f°" % [
				float(stackup["divider_1x1_clearance_mm"]),
				float(stackup["divider_1x2_clearance_mm"]),
				"STRADDLE RUB" if rub_warn else "CLEAR",
				float(stackup["motor_shaft_l_mm"]),
				float(stackup["hub_offset_mm"]),
				float(stackup["tip_angle_front_deg"]) if _view_mode == "side" else float(stackup["tip_angle_lat_deg"]),
			]
			draw_string(font, Vector2(frect.position.x + 5.0, frect.position.y + 12.0), line1_s, HORIZONTAL_ALIGNMENT_LEFT, fw, 9, COL_TEXT if riser_ok else COL_WARN)
			draw_string(font, Vector2(frect.position.x + 5.0, frect.position.y + 26.0), line2_s, HORIZONTAL_ALIGNMENT_LEFT, fw, 8, COL_FAIL if rub_warn else COL_PASS)
			draw_string(font, Vector2(frect.position.x + 5.0, frect.position.y + 41.0), SYNTHETIC_NOTICE, HORIZONTAL_ALIGNMENT_LEFT, fw, 8, Color(COL_WARN.r, COL_WARN.g, COL_WARN.b, 0.86))


func _draw_side_elevation(
	canvas_rect: Rect2,
	stackup: Dictionary,
	anchors: Array,
	active_idx: int,
	font: Font
) -> void:
	var c := _geom.get("config", null) as RobotConfig
	var gates: Dictionary = _geom.get("gates", {}) as Dictionary
	var length_mm := maxf(40.0, float(_geom.get("length_mm", 254.0)))
	var half_l := 0.5 * length_mm
	var wheel_d := float(stackup["wheel_diameter_mm"])
	var wheel_r := float(stackup["wheel_axle_mm"])
	var deck_top := float(stackup["deck_top_mm"])
	var deck_bot := float(stackup["deck_bottom_mm"])
	var riser_mm := float(stackup["caster_riser_mm"])
	var skirt_mm := float(stackup["front_skirt_mm"])
	var rail_mm := float(stackup["pit_rail_height_mm"])
	var motor_d := c.motor_d_mm if c != null else 37.0
	var rear_caster_x := -minf(half_l - 22.0, 84.0)
	var mech_h_mm := (c.mechanism_height_in if c != null else 8.2) * 25.4

	# Floor datum Z = 0
	var fl_l := Vector2(canvas_rect.position.x + 4.0, _last_center_px.y)
	var fl_r := Vector2(canvas_rect.end.x - 4.0, _last_center_px.y)
	draw_line(fl_l, fl_r, COL_TEXT, 1.5)
	draw_dashed_line(Vector2(_last_center_px.x, canvas_rect.position.y + 14.0), Vector2(_last_center_px.x, _last_center_px.y), COL_CENTERLINE, 1.0, 4.0)

	# 10.0 in (254 mm) & 12.0 in (304.8 mm) Start Cube vertical/length envelopes
	var box_ok := bool(gates.get("sizing_box_pass", false))
	var r01_ok := bool(stackup.get("r01_max_start_cube_12in_pass", false))
	var hb_10 := 0.5 * SIZING_BOX_MM
	var e10_tl := _mm_to_px(Vector2(-hb_10, SIZING_BOX_MM))
	var e10_br := _mm_to_px(Vector2(hb_10, 0.0))
	if e10_tl.y >= canvas_rect.position.y:
		var c10 := Color(COL_PASS.r, COL_PASS.g, COL_PASS.b, 0.55 if _show_sizing_box else 0.25) if box_ok else Color(COL_FAIL.r, COL_FAIL.g, COL_FAIL.b, 0.7)
		draw_dashed_line(Vector2(e10_tl.x, e10_br.y), e10_tl, c10, 1.1, 4.0)
		draw_dashed_line(e10_tl, Vector2(e10_br.x, e10_tl.y), c10, 1.1, 4.0)
		draw_dashed_line(Vector2(e10_br.x, e10_tl.y), e10_br, c10, 1.1, 4.0)
	var hb_12 := 0.5 * START_CUBE_MM
	var e12_tl := _mm_to_px(Vector2(-hb_12, minf(START_CUBE_MM, 210.0 if not _show_sizing_box else START_CUBE_MM)))
	var e12_br := _mm_to_px(Vector2(hb_12, 0.0))
	var c12 := Color(COL_MUTED.r, COL_MUTED.g, COL_MUTED.b, 0.48 if _show_sizing_box else 0.25) if r01_ok else Color(COL_FAIL.r, COL_FAIL.g, COL_FAIL.b, 0.72)
	draw_dashed_line(Vector2(e12_tl.x, e12_br.y), e12_tl, c12, 1.0, 3.0)
	draw_dashed_line(Vector2(e12_br.x, e12_tl.y), e12_br, c12, 1.0, 3.0)

	# 1x1 (25.4 mm) & 1x2 (38.1 mm) divider cross-sections + straddle-rub warning
	var rub1 := bool(stackup["straddle_rub_1x1"])
	var rub2 := bool(stackup["straddle_rub_1x2"])
	var d1_rect := Rect2(_mm_to_px(Vector2(-24.0, DIVIDER_1X1_HEIGHT_MM)), _mm_to_px(Vector2(-12.0, 0.0)) - _mm_to_px(Vector2(-24.0, DIVIDER_1X1_HEIGHT_MM)))
	draw_rect(d1_rect, Color(COL_FAIL.r, COL_FAIL.g, COL_FAIL.b, 0.32) if rub1 else Color(COL_PASS.r, COL_PASS.g, COL_PASS.b, 0.24), true)
	draw_rect(d1_rect, COL_FAIL if rub1 else COL_PASS, false, 1.2)
	var d2_rect := Rect2(_mm_to_px(Vector2(12.0, DIVIDER_1X2_HEIGHT_MM)), _mm_to_px(Vector2(24.0, 0.0)) - _mm_to_px(Vector2(12.0, DIVIDER_1X2_HEIGHT_MM)))
	draw_rect(d2_rect, Color(COL_WARN.r, COL_WARN.g, COL_WARN.b, 0.30) if rub2 else Color(COL_PASS.r, COL_PASS.g, COL_PASS.b, 0.22), true)
	draw_rect(d2_rect, COL_WARN if rub2 else COL_PASS, false, 1.2)

	# 14 mm pit rail ahead of front skirt
	if rail_mm > 0.1:
		var pr_tl := _mm_to_px(Vector2(half_l + 4.0, rail_mm))
		var pr_br := _mm_to_px(Vector2(half_l + 18.0, 0.0))
		draw_rect(Rect2(pr_tl, pr_br - pr_tl), Color(COL_INTAKE_STROKE.r, COL_INTAKE_STROKE.g, COL_INTAKE_STROKE.b, 0.28), true)
		draw_rect(Rect2(pr_tl, pr_br - pr_tl), COL_INTAKE_STROKE, false, 1.2)

	# Rear ball caster + 6.905 mm riser stack
	var ball_r := 9.525
	var ball_c := _mm_to_px(Vector2(rear_caster_x, ball_r))
	draw_circle(ball_c, maxf(2.5, ball_r * _last_scale_px_per_mm), Color(0.75, 0.82, 0.90, 0.45))
	var ris_tl := _mm_to_px(Vector2(rear_caster_x - 10.0, deck_bot))
	var ris_br := _mm_to_px(Vector2(rear_caster_x + 10.0, CASTER_MOUNT_Z_MM))
	if riser_mm > 0.0:
		draw_rect(Rect2(ris_tl, ris_br - ris_tl), Color(COL_PASS.r, COL_PASS.g, COL_PASS.b, 0.38), true)
		draw_rect(Rect2(ris_tl, ris_br - ris_tl), COL_PASS, false, 1.0)

	# Deck plate X-Z section
	var dk_tl := _mm_to_px(Vector2(-half_l, deck_top))
	var dk_br := _mm_to_px(Vector2(half_l, deck_bot))
	draw_rect(Rect2(dk_tl, dk_br - dk_tl), COL_DECK_FILL, true)
	draw_rect(Rect2(dk_tl, dk_br - dk_tl), COL_DECK_STROKE, false, 1.6)

	# Drive wheel side profile (centered at X=0, Z=wheel_r) + motor housing
	var w_ctr := _mm_to_px(Vector2(0.0, wheel_r))
	var w_rad_px := wheel_r * _last_scale_px_per_mm
	draw_circle(w_ctr, w_rad_px, COL_WHEEL_FILL)
	draw_arc(w_ctr, w_rad_px, 0.0, TAU, 28, COL_WHEEL_STROKE, 1.4, true)
	if _show_motor_bodies:
		draw_arc(w_ctr, 0.5 * motor_d * _last_scale_px_per_mm, 0.0, TAU, 20, COL_MOTOR_STROKE, 1.1, true)
	draw_circle(w_ctr, 2.5, COL_TEXT)

	# Front pickup / skirt & mechanism height silhouette
	if c != null and c.has_pickup:
		var sk_tl := _mm_to_px(Vector2(half_l - 12.0, mech_h_mm))
		var sk_br := _mm_to_px(Vector2(half_l, skirt_mm))
		draw_rect(Rect2(sk_tl, sk_br - sk_tl), Color(COL_INTAKE_STROKE.r, COL_INTAKE_STROKE.g, COL_INTAKE_STROKE.b, 0.16), true)
		draw_rect(Rect2(sk_tl, sk_br - sk_tl), COL_INTAKE_STROKE, false, 1.2)

	# Braking / curb CoM tipping cone
	var com_pt := Vector2(float(stackup["com_x_mm"]), float(stackup["com_z_mm"]))
	var com_px := _mm_to_px(com_pt)
	var f_toe_px := _mm_to_px(Vector2(half_l, 0.0))
	var r_toe_px := _mm_to_px(Vector2(rear_caster_x, 0.0))
	draw_colored_polygon(PackedVector2Array([com_px, f_toe_px, r_toe_px]), Color(COL_MEASURE.r, COL_MEASURE.g, COL_MEASURE.b, 0.10))
	draw_dashed_line(com_px, f_toe_px, Color(COL_MEASURE.r, COL_MEASURE.g, COL_MEASURE.b, 0.78), 1.1, 3.0)
	draw_dashed_line(com_px, r_toe_px, Color(COL_MEASURE.r, COL_MEASURE.g, COL_MEASURE.b, 0.78), 1.1, 3.0)

	_draw_section_anchors(anchors, active_idx)
	if font != null and bool(stackup["straddle_rub_warning"]):
		draw_string(font, Vector2(canvas_rect.position.x + 6.0, canvas_rect.position.y + 24.0), "STRADDLE-RUB WARN (%.1fmm < 25.4)" % deck_bot, HORIZONTAL_ALIGNMENT_LEFT, canvas_rect.size.x - 56.0, 8, COL_FAIL)


func _draw_axle_section(
	canvas_rect: Rect2,
	stackup: Dictionary,
	anchors: Array,
	active_idx: int,
	font: Font
) -> void:
	var c := _geom.get("config", null) as RobotConfig
	var gates: Dictionary = _geom.get("gates", {}) as Dictionary
	var width_mm := maxf(40.0, float(_geom.get("width_mm", 254.0)))
	var half_w := 0.5 * width_mm
	var track_mm := c.track_mm if c != null else 190.0
	var half_track := 0.5 * track_mm
	var wheel_w := c.wheel_width_mm if c != null else 13.5
	var wheel_d := float(stackup["wheel_diameter_mm"])
	var axle_z := float(stackup["wheel_axle_mm"])
	var deck_top := float(stackup["deck_top_mm"])
	var deck_bot := float(stackup["deck_bottom_mm"])
	var motor_l := c.motor_l_mm if c != null else 70.0
	var motor_d := c.motor_d_mm if c != null else 37.0
	var hub_off := float(stackup["hub_offset_mm"])
	var shaft_l := float(stackup["motor_shaft_l_mm"])

	# Floor datum Z = 0 & vertical centerline Y = 0
	draw_line(Vector2(canvas_rect.position.x + 4.0, _last_center_px.y), Vector2(canvas_rect.end.x - 4.0, _last_center_px.y), COL_TEXT, 1.5)
	draw_dashed_line(Vector2(_last_center_px.x, canvas_rect.position.y + 14.0), Vector2(_last_center_px.x, _last_center_px.y), COL_CENTERLINE, 1.0, 4.0)

	# 10.0 in & 12.0 in lateral envelopes
	var box_ok := bool(gates.get("sizing_box_pass", false))
	var hb_10 := 0.5 * SIZING_BOX_MM
	var e10_tl := _mm_to_px(Vector2(-hb_10, SIZING_BOX_MM))
	var e10_br := _mm_to_px(Vector2(hb_10, 0.0))
	if e10_tl.y >= canvas_rect.position.y:
		var c10 := Color(COL_PASS.r, COL_PASS.g, COL_PASS.b, 0.55 if _show_sizing_box else 0.25) if box_ok else Color(COL_FAIL.r, COL_FAIL.g, COL_FAIL.b, 0.7)
		draw_dashed_line(Vector2(e10_tl.x, e10_br.y), e10_tl, c10, 1.1, 4.0)
		draw_dashed_line(Vector2(e10_br.x, e10_tl.y), e10_br, c10, 1.1, 4.0)

	# Centered 1x1 (25.4 mm) & 1x2 (38.1 mm) divider cross-sections under centerline
	var rub1 := bool(stackup["straddle_rub_1x1"])
	var d1_tl := _mm_to_px(Vector2(-12.7, DIVIDER_1X1_HEIGHT_MM))
	var d1_br := _mm_to_px(Vector2(12.7, 0.0))
	draw_rect(Rect2(d1_tl, d1_br - d1_tl), Color(COL_FAIL.r, COL_FAIL.g, COL_FAIL.b, 0.30) if rub1 else Color(COL_PASS.r, COL_PASS.g, COL_PASS.b, 0.22), true)
	draw_rect(Rect2(d1_tl, d1_br - d1_tl), COL_FAIL if rub1 else COL_PASS, false, 1.2)
	var d2_tl := _mm_to_px(Vector2(-9.5, DIVIDER_1X2_HEIGHT_MM))
	var d2_br := _mm_to_px(Vector2(9.5, 0.0))
	draw_dashed_line(d2_tl, Vector2(d2_br.x, d2_tl.y), COL_WARN, 1.1, 3.0)
	draw_dashed_line(d2_tl, Vector2(d2_tl.x, d2_br.y), COL_WARN, 1.0, 3.0)
	draw_dashed_line(Vector2(d2_br.x, d2_tl.y), d2_br, COL_WARN, 1.0, 3.0)

	# Deck plate Y-Z section
	var dk_tl := _mm_to_px(Vector2(-half_w, deck_top))
	var dk_br := _mm_to_px(Vector2(half_w, deck_bot))
	draw_rect(Rect2(dk_tl, dk_br - dk_tl), COL_DECK_FILL, true)
	draw_rect(Rect2(dk_tl, dk_br - dk_tl), COL_DECK_STROKE, false, 1.6)

	# Wheels, gearmotors, and 16 mm vs 22 mm D-shaft hub engagement
	var hub_conflict := bool(stackup["motor_hub_conflict"])
	for s_sign: float in [-1.0, 1.0]:
		var wc := s_sign * half_track
		var w_tl := _mm_to_px(Vector2(wc - 0.5 * wheel_w, wheel_d))
		var w_br := _mm_to_px(Vector2(wc + 0.5 * wheel_w, 0.0))
		draw_rect(Rect2(w_tl, w_br - w_tl), COL_WHEEL_FILL, true)
		draw_rect(Rect2(w_tl, w_br - w_tl), COL_WHEEL_STROKE, false, 1.3)

		var face_y := s_sign * (half_track - hub_off)
		var inb_y := s_sign * (half_track - hub_off - motor_l)
		var m_tl := _mm_to_px(Vector2(minf(face_y, inb_y), axle_z + 0.5 * motor_d))
		var m_br := _mm_to_px(Vector2(maxf(face_y, inb_y), axle_z - 0.5 * motor_d))
		draw_rect(Rect2(m_tl, m_br - m_tl), COL_MOTOR_FILL, true)
		draw_rect(Rect2(m_tl, m_br - m_tl), COL_MOTOR_STROKE, false, 1.1)

		# 16 mm published D-shaft vs 22 mm historical STEP shaft
		var sh16_end := _mm_to_px(Vector2(face_y + s_sign * shaft_l, axle_z))
		var sh22_end := _mm_to_px(Vector2(face_y + s_sign * HISTORICAL_D_SHAFT_MM, axle_z))
		var sh_base := _mm_to_px(Vector2(face_y, axle_z))
		draw_line(sh_base, sh22_end, Color(COL_WARN.r, COL_WARN.g, COL_WARN.b, 0.55), 2.0)
		draw_line(sh_base, sh16_end, COL_FAIL if hub_conflict else COL_PASS, 3.0)

	# Lateral CoM tipping cone
	var com_px := _mm_to_px(Vector2(0.0, float(stackup["com_z_mm"])))
	var wl_px := _mm_to_px(Vector2(-half_track, 0.0))
	var wr_px := _mm_to_px(Vector2(half_track, 0.0))
	draw_colored_polygon(PackedVector2Array([com_px, wl_px, wr_px]), Color(COL_MEASURE.r, COL_MEASURE.g, COL_MEASURE.b, 0.10))
	draw_dashed_line(com_px, wl_px, Color(COL_MEASURE.r, COL_MEASURE.g, COL_MEASURE.b, 0.78), 1.1, 3.0)
	draw_dashed_line(com_px, wr_px, Color(COL_MEASURE.r, COL_MEASURE.g, COL_MEASURE.b, 0.78), 1.1, 3.0)

	_draw_section_anchors(anchors, active_idx)
	if font != null and hub_conflict:
		draw_string(font, Vector2(canvas_rect.position.x + 6.0, canvas_rect.position.y + 24.0), "D-SHAFT %.0fmm < HUB %.1fmm (vs 22mm STEP)" % [shaft_l, hub_off], HORIZONTAL_ALIGNMENT_LEFT, canvas_rect.size.x - 56.0, 8, COL_WARN)


func _draw_section_anchors(anchors: Array, active_idx: int) -> void:
	for i in range(anchors.size()):
		var ad: Dictionary = anchors[i] as Dictionary
		var pt := _mm_to_px(Vector2(float(ad.get("x", 0.0)), float(ad.get("y", 0.0))))
		var kind := str(ad.get("kind", "motor"))
		var acol: Color = HOLE_COLORS.get(kind, COL_TEXT) as Color
		draw_circle(pt, 3.2, Color(0.02, 0.04, 0.07, 0.95))
		draw_arc(pt, 3.2, 0.0, TAU, 14, acol, 1.3, true)
		if i == active_idx:
			draw_arc(pt, 6.0, 0.0, TAU, 16, Color(1.0, 1.0, 1.0, 0.95), 1.4, true)
