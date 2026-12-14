class_name MissionRoutePlanner
extends RefCounted

const R_TURN := 7.5
const GATE := Vector2(36.5, 24.0)
const PIT_LANE_X := 16.6
const LOW_LANE := 16.5
const HIGH_LANE := 31.5
const ROUTE_STEP := 0.5
const CORRIDOR_MARGIN_IN := 0.25
const REPLAN_LOOKAHEAD_IN := 30.0

var world: RulesetWorld = null
var cfg: RobotConfig = null
var layout: ArenaLayoutModel = null

var controller_mode: String = "classical"
var contact_aware_lanes: bool = false
var pit_align_entry: bool = false
var physical_exchange: bool = true
var attempt_exchange: bool = true
var resolved_box: int = 1
var pico2_loop: bool = false

var routes: Dictionary = {}
var lap_length_in: float = 160.0
var route_name: String = ""
var route_index: int = 0
var route_done: bool = false
var cw_merge_y: float = 31.5

var pit_stage: String = ""
var exit_pit_replanned: bool = false
var exit_pit_cleared_rails: bool = false
var to_pit_replanned: bool = false
var last_pit_replan_t: float = -10.0
var last_pit_replan_vmap_ver: int = -1
var to_pit_alt_entrance: bool = false

var stall_spot_count: int = 0
var lane_flip_ids: Dictionary = {}
var replanned_vehicle_count: int = 0
var replan_count: int = 0
var sensed_precision_mode: bool = false
var last_sensed_replan_t: float = -10.0
var last_sensed_centers: Dictionary = {}
var last_ekf_cov_xy_trace: float = 0.0
var last_cov_inflate_in: float = 0.0
var oracle_free: bool = false
var oracle_reads_count: int = 0

var to_pit_detour_active: bool = false
var _enforced_lock_side: String = ""
var _enforced_lock_outer: bool = false
var _enforced_lock_active: bool = false

var _route_factory: Callable = Callable()
var _pit_corner_fn: Callable = Callable()


func set_callbacks(route_factory: Callable, pit_corner_fn: Callable) -> void:
	_route_factory = route_factory
	_pit_corner_fn = pit_corner_fn


func configure(
	p_world: RulesetWorld,
	p_cfg: RobotConfig,
	p_layout: ArenaLayoutModel,
	opts: Dictionary
) -> void:
	world = p_world
	cfg = p_cfg
	layout = p_layout
	controller_mode = str(opts.get("controller_mode", controller_mode))
	contact_aware_lanes = bool(opts.get("contact_aware_lanes", contact_aware_lanes))
	pit_align_entry = bool(opts.get("pit_align_entry", pit_align_entry))
	physical_exchange = bool(opts.get("physical_exchange", physical_exchange))
	attempt_exchange = bool(opts.get("attempt_exchange", attempt_exchange))
	resolved_box = int(opts.get("resolved_box", resolved_box))
	pico2_loop = bool(opts.get("pico2_loop", pico2_loop))
	sensed_precision_mode = bool(opts.get("sensed_precision_mode", false))
	oracle_free = bool(opts.get("oracle_free", controller_mode == "sensed_recovery"))


func _is_oracle_free() -> bool:
	return oracle_free or controller_mode == "sensed_recovery"


func reset_state() -> void:
	replanned_vehicle_count = 0
	replan_count = 0
	last_sensed_replan_t = -10.0
	last_sensed_centers.clear()
	route_name = ""
	route_index = 0
	route_done = false
	lane_flip_ids.clear()
	pit_stage = ""
	exit_pit_replanned = false
	exit_pit_cleared_rails = false
	to_pit_replanned = false
	last_pit_replan_t = -10.0
	last_pit_replan_vmap_ver = -1
	to_pit_alt_entrance = false
	to_pit_detour_active = false
	cw_merge_y = 31.5
	stall_spot_count = 0
	last_ekf_cov_xy_trace = 0.0
	last_cov_inflate_in = 0.0
	oracle_reads_count = 0
	_enforced_lock_active = false
	_enforced_lock_side = ""
	_enforced_lock_outer = false


func _make_route(pts: PackedVector2Array) -> Variant:
	if _route_factory.is_valid():
		return _route_factory.call(pts)
	return null


func _get_pit_corner_and_goal(phase_name: String) -> Array:
	if _pit_corner_fn.is_valid():
		return _pit_corner_fn.call(phase_name)
	var box := {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0, "center_in": Vector2(7.0, 9.0)}
	if world != null:
		var found := world.get_pit_box(resolved_box)
		if not found.is_empty():
			box = found
	var box_cy := 0.5 * (float(box["y0"]) + float(box["y1"]))
	return [Vector2(PIT_LANE_X, box_cy), Vector2(float(box["x0"]) + 7.6, box_cy)]


func build_routes() -> void:
	var start_c := Vector2(19.479, 39.0)
	if world != null and world.start_box_in.has("center_in"):
		start_c = world.start_box_in["center_in"]

	var box := {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0, "center_in": Vector2(7.0, 9.0)}
	if world != null:
		var found := world.get_pit_box(resolved_box)
		if not found.is_empty():
			box = found
	var box_cy := 0.5 * (float(box["y0"]) + float(box["y1"]))
	var bc := Vector2(float(box["x0"]) + 7.6, box_cy)

	var high_exit := [
		Vector2(31.0, 39.25),
		Vector2(34.0, 36.5),
		Vector2(35.8, 33.0),
		Vector2(36.5, 29.0),
		GATE,
	]
	var init_obs := []
	if not _is_oracle_free() and layout != null:
		oracle_reads_count += 1
		init_obs = layout.get_plush_obstacles()
		for h in layout.get_human_discs():
			var hx := float(h.get("cx_in", 0.0))
			if hx >= 44.0 and hx <= 80.0:
				init_obs.append(h)

	rebuild_lap_route(init_obs)

	var is_cw_live := contact_aware_lanes and world != null and world.direction == "cw"
	var enter_pts := PackedVector2Array([start_c])
	if is_cw_live:
		cw_merge_y = compute_cw_merge_y(init_obs)
		if absf(cw_merge_y - 31.5) < 0.1:
			enter_pts.append_array(polyline([
				start_c,
				Vector2(24.0, 39.25),
				Vector2(31.0, 39.25),
				Vector2(35.5, 37.0),
				Vector2(39.5, 34.0),
				Vector2(42.5, 31.5),
			]))
		else:
			enter_pts.append_array(polyline([
				start_c,
				Vector2(24.0, 39.25),
				Vector2(31.0, 39.25),
				Vector2(36.0, lerpf(39.25, cw_merge_y, 0.35)),
				Vector2(40.0, lerpf(39.25, cw_merge_y, 0.75)),
				Vector2(42.5, cw_merge_y),
			]))
	else:
		enter_pts.append_array(polyline([start_c, Vector2(24.0, 39.25)] + high_exit))

	routes["ENTER"] = _make_route(enter_pts)
	rebuild_pit_routes_for_box()


func rebuild_pit_routes_for_box() -> void:
	var box := {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0, "center_in": Vector2(7.0, 9.0)}
	if world != null:
		var found := world.get_pit_box(resolved_box)
		if not found.is_empty():
			box = found
	var box_cy := 0.5 * (float(box["y0"]) + float(box["y1"]))
	var bc := Vector2(float(box["x0"]) + 7.6, box_cy)
	var high_exit := [
		Vector2(31.0, 39.25),
		Vector2(34.0, 36.5),
		Vector2(35.8, 33.0),
		Vector2(36.5, 29.0),
		GATE,
	]
	var is_cw_live := contact_aware_lanes and world != null and world.direction == "cw"
	var lane_x := PIT_LANE_X
	var to_box_pts := PackedVector2Array([GATE])
	var from_box_pts := PackedVector2Array()
	if is_cw_live:
		var cw_pit_in: Array = [
			GATE,
			Vector2(36.5, 29.0),
			Vector2(35.8, 33.0),
			Vector2(34.0, 36.5),
			Vector2(31.0, 39.25),
			Vector2(24.0, 39.25),
			Vector2(lane_x, 39.25),
		]
		if absf(bc.y - 39.25) > 0.2:
			cw_pit_in.append(Vector2(lane_x, bc.y))
		cw_pit_in.append(bc)
		to_box_pts.append_array(polyline(cw_pit_in))

		from_box_pts = polyline([
			bc,
			Vector2(lane_x, bc.y),
			Vector2(lane_x, 9.0),
			Vector2(28.0, 9.0),
			Vector2(34.0, 11.0),
			Vector2(36.5, 16.0),
			GATE,
		])
	else:
		var approach: Array = [Vector2(lane_x, 9.0)]
		if resolved_box != 1:
			approach.append(Vector2(lane_x, bc.y))
		approach.append(bc)
		to_box_pts.append_array(polyline([GATE, Vector2(36.5, 16.0), Vector2(34.0, 11.0), Vector2(28.0, 9.0)] + approach))

		from_box_pts = polyline(
			[bc, Vector2(lane_x, bc.y), Vector2(lane_x, 39.25), Vector2(24.0, 39.25)] + high_exit
		)

	routes["TO_PIT"] = _make_route(to_box_pts)
	routes["EXIT_PIT"] = _make_route(from_box_pts)
	routes["PARK"] = _make_route(to_box_pts)


func compute_cw_merge_y(obs_list: Array = [], ekf_cov_xy_trace: float = 0.0) -> float:
	var cov_inf := SensorSuite.compute_cov_clearance_inflate_in(ekf_cov_xy_trace)
	var robot_w := 10.0
	if cfg != null:
		robot_w = float(cfg.evaluate_gates().get("overall_width_in", 10.0))
	var merge_blocked := false
	for obs_v in obs_list:
		if not (obs_v is Dictionary):
			continue
		var obs: Dictionary = obs_v as Dictionary
		if str(obs.get("side", "high" if float(obs.get("cy_in", 0.0)) >= 24.0 else "low")) != "high":
			continue
		var poly := SensorSuite.obstacle_to_polygon(obs, cov_inf)
		if poly.size() < 3:
			continue
		var ox0 := INF
		var oy0 := INF
		var oy1 := -INF
		for p in poly:
			ox0 = minf(ox0, p.x)
			oy0 = minf(oy0, p.y)
			oy1 = maxf(oy1, p.y)
		if ox0 <= 47.5 and oy0 <= 31.5 + 0.5 * robot_w + 0.75 + cov_inf and oy1 >= 31.5 - 0.5 * robot_w - 0.75 - cov_inf:
			merge_blocked = true
			break
	if not merge_blocked:
		return 31.5
	var max_y := minf(40.5, maxf(29.5, 47.0 - 0.5 * robot_w - 0.75 - cov_inf))
	if routes.has("LAP"):
		var lap_r: Variant = routes["LAP"]
		if lap_r != null:
			for pt in lap_r.pts:
				if pt.x >= 44.0 and pt.y >= 24.0:
					return clampf(pt.y, 29.5, max_y)
	return 31.5


func rebuild_lap_route(obs_list: Array, ekf_cov_xy_trace: float = 0.0) -> void:
	last_ekf_cov_xy_trace = maxf(0.0, ekf_cov_xy_trace) if is_finite(ekf_cov_xy_trace) else 0.0
	var cov_inf := SensorSuite.compute_cov_clearance_inflate_in(ekf_cov_xy_trace)
	last_cov_inflate_in = cov_inf
	var direction := world.direction if world != null else "ccw"
	var robot_w := 10.0
	if cfg != null:
		robot_w = float(cfg.evaluate_gates().get("overall_width_in", 10.0))

	var low_obs: Array = []
	var high_obs: Array = []
	for obs in obs_list:
		var side := str(obs.get("side", "low" if float(obs.get("cy_in", 0.0)) < 24.0 else "high"))
		if side == "low":
			low_obs.append(obs)
		elif side == "high":
			high_obs.append(obs)

	var r_east := R_TURN
	var r_west := R_TURN
	if contact_aware_lanes:
		var allow_tight_east := stall_spot_count >= 2
		r_east = choose_arc_radius(Vector2(80.0, 24.0), true, obs_list, robot_w, allow_tight_east, cov_inf)
		r_west = choose_arc_radius(Vector2(44.0, 24.0), false, obs_list, robot_w, false, cov_inf)

	var loop_pts := PackedVector2Array([GATE])
	if not contact_aware_lanes:
		if direction == "cw":
			var high_spans := build_spans("high", high_obs, 44.0, 80.0, robot_w, cov_inf)
			var low_spans := build_spans("low", low_obs, 80.0, 44.0, robot_w, cov_inf)
			loop_pts.append_array(arc_pts(Vector2(44.0, 24.0), PI, 0.5 * PI))
			loop_pts.append_array(profile_straight(44.0, 80.0, HIGH_LANE, high_spans, HIGH_LANE))
			loop_pts.append_array(arc_pts(Vector2(80.0, 24.0), 0.5 * PI, -0.5 * PI))
			loop_pts.append_array(profile_straight(80.0, 44.0, LOW_LANE, low_spans, LOW_LANE))
			loop_pts.append_array(arc_pts(Vector2(44.0, 24.0), 1.5 * PI, PI))
		else:
			var low_spans := build_spans("low", low_obs, 44.0, 80.0, robot_w, cov_inf)
			var high_spans := build_spans("high", high_obs, 80.0, 44.0, robot_w, cov_inf)
			loop_pts.append_array(arc_pts(Vector2(44.0, 24.0), PI, 1.5 * PI))
			loop_pts.append_array(profile_straight(44.0, 80.0, LOW_LANE, low_spans, LOW_LANE))
			loop_pts.append_array(arc_pts(Vector2(80.0, 24.0), -0.5 * PI, 0.5 * PI))
			loop_pts.append_array(profile_straight(80.0, 44.0, HIGH_LANE, high_spans, HIGH_LANE))
			loop_pts.append_array(arc_pts(Vector2(44.0, 24.0), 0.5 * PI, PI))
	elif direction == "cw":
		var is_enf_cw := world != null and world.lane_rule == "enforced"
		var x_west_cw := 40.5 if is_enf_cw else 44.0
		var r_west_cw := minf(r_west, 5.75) if is_enf_cw else r_west
		var x_east := 82.0 if is_enf_cw else 80.0
		var r_east_eff := minf(r_east, 6.75) if is_enf_cw else r_east
		if needs_tight_east_exit(obs_list, robot_w, cov_inf) or stall_spot_count >= 2:
			x_east = 81.0 if ((is_enf_cw or r_east < 7.0) and stall_spot_count >= 2) else 81.5
			if robot_w < 9.5:
				r_east_eff = minf(r_east, 6.25)
			elif (is_enf_cw or r_east < 7.0) and stall_spot_count >= 2:
				r_east_eff = clampf(r_east, 5.75, 6.75)
			else:
				r_east_eff = clampf(r_east, 7.25, maxf(7.25, 88.5 - x_east))
		var max_safe_r_east := maxf(6.25, 95.0 - 0.5 * robot_w - 1.25 - x_east)
		r_east_eff = minf(r_east_eff, max_safe_r_east)
		var high_spans := build_spans("high", high_obs, x_west_cw, x_east, robot_w, cov_inf)
		var low_spans := build_spans("low", low_obs, x_east, x_west_cw, robot_w, cov_inf)
		var straight_blend := 12.0 if controller_mode == "sensed_recovery" else 18.0
		var high_y_in := 24.0 + r_west_cw
		var high_y_out := 24.0 + r_east_eff
		var low_y_in := 24.0 - r_east_eff
		var low_y_out := 24.0 - r_west_cw
		if is_enf_cw:
			if not high_spans.is_empty():
				high_y_in = float(high_spans[0]["y"])
				high_y_out = float(high_spans[high_spans.size() - 1]["y"])
			else:
				var hy_def := (39.25 if _enforced_lock_outer else 32.75) if (_enforced_lock_active and _enforced_lock_side == "high") else 32.75
				high_y_in = hy_def
				high_y_out = hy_def
			if not low_spans.is_empty():
				low_y_in = float(low_spans[0]["y"])
				low_y_out = float(low_spans[low_spans.size() - 1]["y"])
			else:
				var ly_def := (8.75 if _enforced_lock_outer else 15.25) if (_enforced_lock_active and _enforced_lock_side == "low") else 15.25
				low_y_in = ly_def
				low_y_out = ly_def
		var is_compact_round_cw := cfg != null and cfg.chassis_shape == "round" and robot_w < 9.5
		var sensed_lead_cw := 0.14 if (is_compact_round_cw and controller_mode == "sensed_recovery") else 0.0
		var high_pts := profile_straight(x_west_cw, x_east, high_y_in, high_spans, high_y_out, straight_blend, 2.0, true, is_compact_round_cw, sensed_lead_cw)
		var low_pts := profile_straight(x_east, x_west_cw, low_y_in, low_spans, low_y_out, straight_blend, 2.0, true, is_compact_round_cw, sensed_lead_cw)
		var high_y0 := high_pts[0].y if not high_pts.is_empty() else (24.0 + r_west_cw)
		var high_y1 := high_pts[high_pts.size() - 1].y if not high_pts.is_empty() else (24.0 + r_east_eff)
		var low_y0 := low_pts[0].y if not low_pts.is_empty() else (24.0 - r_east_eff)
		var low_y1 := low_pts[low_pts.size() - 1].y if not low_pts.is_empty() else (24.0 - r_west_cw)
		var min_ry_base_cw := 5.38 if is_compact_round_cw else 5.75
		var min_ry_west := 6.75 if r_west_cw < 6.5 else min_ry_base_cw
		var min_ry_east := 6.75 if r_east_eff < 6.5 else min_ry_base_cw
		loop_pts.append_array(quarter_ellipse_pts(Vector2(x_west_cw, 24.0), PI, 0.5 * PI, r_west_cw, maxf(min_ry_west, high_y0 - 24.0)))
		loop_pts.append_array(high_pts)
		loop_pts.append_array(quarter_ellipse_pts(Vector2(x_east, 24.0), 0.5 * PI, 0.0, r_east_eff, maxf(min_ry_east, high_y1 - 24.0)))
		loop_pts.append_array(quarter_ellipse_pts(Vector2(x_east, 24.0), 0.0, -0.5 * PI, r_east_eff, maxf(min_ry_east, 24.0 - low_y0)))
		loop_pts.append_array(low_pts)
		loop_pts.append_array(quarter_ellipse_pts(Vector2(x_west_cw, 24.0), 1.5 * PI, PI, r_west_cw, maxf(min_ry_west, 24.0 - low_y1)))
	else:
		var is_enf_ccw := world != null and world.lane_rule == "enforced"
		var x_west_ccw := 40.5 if is_enf_ccw else 44.0
		var r_west_ccw := minf(r_west, 5.75) if is_enf_ccw else r_west
		var x_east := 82.0 if is_enf_ccw else 80.0
		var r_east_eff := minf(r_east, 6.75) if is_enf_ccw else r_east
		if needs_tight_east_exit(obs_list, robot_w, cov_inf) or stall_spot_count >= 2:
			x_east = 81.0 if ((is_enf_ccw or r_east < 7.0) and stall_spot_count >= 2) else 81.5
			if robot_w < 9.5:
				r_east_eff = minf(r_east, 6.25)
			elif (is_enf_ccw or r_east < 7.0) and stall_spot_count >= 2:
				r_east_eff = clampf(r_east, 5.75, 6.75)
			else:
				r_east_eff = clampf(r_east, 7.25, maxf(7.25, 88.5 - x_east))
		var max_safe_r_east := maxf(6.25, 95.0 - 0.5 * robot_w - 1.25 - x_east)
		r_east_eff = minf(r_east_eff, max_safe_r_east)
		var low_spans := build_spans("low", low_obs, x_west_ccw, x_east, robot_w, cov_inf)
		var high_spans := build_spans("high", high_obs, x_east, x_west_ccw, robot_w, cov_inf)
		var straight_blend := 12.0 if controller_mode == "sensed_recovery" else 18.0
		var low_y_in := 24.0 - r_west_ccw
		var low_y_out := 24.0 - r_east_eff
		var high_y_in := 24.0 + r_east_eff
		var high_y_out := 24.0 + r_west_ccw
		if is_enf_ccw:
			if not low_spans.is_empty():
				low_y_in = float(low_spans[0]["y"])
				low_y_out = float(low_spans[low_spans.size() - 1]["y"])
			else:
				var ly_fb := (8.75 if _enforced_lock_outer else 15.25) if (_enforced_lock_active and _enforced_lock_side == "low") else 15.25
				low_y_in = ly_fb
				low_y_out = ly_fb
			if not high_spans.is_empty():
				high_y_in = float(high_spans[0]["y"])
				high_y_out = float(high_spans[high_spans.size() - 1]["y"])
			else:
				var hy_fb := (39.25 if _enforced_lock_outer else 32.75) if (_enforced_lock_active and _enforced_lock_side == "high") else 32.75
				high_y_in = hy_fb
				high_y_out = hy_fb
		var is_compact_round_ccw := cfg != null and cfg.chassis_shape == "round" and robot_w < 9.5
		var sensed_lead_ccw := 0.14 if (is_compact_round_ccw and controller_mode == "sensed_recovery") else 0.0
		var low_pts := profile_straight(x_west_ccw, x_east, low_y_in, low_spans, low_y_out, straight_blend, 2.0, true, is_compact_round_ccw, sensed_lead_ccw)
		var high_pts := profile_straight(x_east, x_west_ccw, high_y_in, high_spans, high_y_out, straight_blend, 2.0, true, is_compact_round_ccw, sensed_lead_ccw)
		var low_y0 := low_pts[0].y if not low_pts.is_empty() else (24.0 - r_west_ccw)
		var low_y1 := low_pts[low_pts.size() - 1].y if not low_pts.is_empty() else (24.0 - r_east_eff)
		var high_y0 := high_pts[0].y if not high_pts.is_empty() else (24.0 + r_east_eff)
		var high_y1 := high_pts[high_pts.size() - 1].y if not high_pts.is_empty() else (24.0 + r_west_ccw)
		var min_ry_base_ccw := 5.38 if is_compact_round_ccw else 5.75
		var min_ry_west := 6.75 if r_west_ccw < 6.5 else min_ry_base_ccw
		var min_ry_east := 6.75 if r_east_eff < 6.5 else min_ry_base_ccw
		loop_pts.append_array(quarter_ellipse_pts(Vector2(x_west_ccw, 24.0), PI, 1.5 * PI, r_west_ccw, maxf(min_ry_west, 24.0 - low_y0)))
		loop_pts.append_array(low_pts)
		loop_pts.append_array(quarter_ellipse_pts(Vector2(x_east, 24.0), -0.5 * PI, 0.0, r_east_eff, maxf(min_ry_east, 24.0 - low_y1)))
		loop_pts.append_array(quarter_ellipse_pts(Vector2(x_east, 24.0), 0.0, 0.5 * PI, r_east_eff, maxf(min_ry_east, high_y0 - 24.0)))
		loop_pts.append_array(high_pts)
		loop_pts.append_array(quarter_ellipse_pts(Vector2(x_west_ccw, 24.0), 0.5 * PI, PI, r_west_ccw, maxf(min_ry_west, high_y1 - 24.0)))

	var lap_r: Variant = _make_route(loop_pts)
	routes["LAP"] = lap_r
	lap_length_in = float(lap_r.length) if lap_r != null else 160.0


func rebuild_exit_pit_route(pose_in: Vector3, live_obs: Array, ekf_cov_xy_trace: float = 0.0) -> void:
	last_ekf_cov_xy_trace = maxf(0.0, ekf_cov_xy_trace) if is_finite(ekf_cov_xy_trace) else 0.0
	var cov_inf := SensorSuite.compute_cov_clearance_inflate_in(ekf_cov_xy_trace)
	last_cov_inflate_in = cov_inf
	var box := {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0, "center_in": Vector2(7.0, 9.0)}
	if world != null:
		var found := world.get_pit_box(resolved_box)
		if not found.is_empty():
			box = found
	var box_cy := 0.5 * (float(box["y0"]) + float(box["y1"]))
	var exit_y := (box_cy - 2.0) if pit_align_entry else box_cy

	var merge_probes: Array[Vector2] = [
		Vector2(34.0, 36.5),
		Vector2(35.8, 33.0),
		Vector2(36.5, 29.0),
	]
	var merge_blocked := false
	for obs_v in live_obs:
		if not (obs_v is Dictionary):
			continue
		var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
		if poly.size() < 3:
			continue
		for mp in merge_probes:
			if SensorSuite.circle_polygon_distance(mp.x, mp.y, 0.0, poly) < 6.5 + cov_inf:
				merge_blocked = true
				break
		if merge_blocked:
			break

	var prefer_south_exit := contact_aware_lanes and world != null and world.direction == "cw"
	var use_south_exit := false
	if prefer_south_exit:
		var cw_south_probes: Array[Vector2] = [
			Vector2(16.6, 9.0),
			Vector2(22.0, 9.0),
			Vector2(28.0, 9.0),
			Vector2(33.5, 11.0),
			Vector2(35.5, 14.0),
		]
		var cw_south_clear := true
		for obs_v in live_obs:
			if not (obs_v is Dictionary):
				continue
			var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
			if poly.size() < 3:
				continue
			for sp in cw_south_probes:
				if SensorSuite.circle_polygon_distance(sp.x, sp.y, 0.0, poly) < 6.0 + cov_inf:
					cw_south_clear = false
					break
			if not cw_south_clear:
				break
		if cw_south_clear and not _is_oracle_free() and layout != null:
			for h in layout.get_human_discs():
				var hc := Vector2(float(h.get("cx_in", 0.0)), float(h.get("cy_in", 0.0)))
				var hr := float(h.get("radius_in", 5.0)) + 5.5 + cov_inf
				for sp in cw_south_probes:
					if sp.distance_to(hc) < hr:
						cw_south_clear = false
						break
				if not cw_south_clear:
					break
		use_south_exit = cw_south_clear
	elif merge_blocked:
		var west_channel_probes: Array[Vector2] = [
			Vector2(33.3, 35.0),
			Vector2(33.3, 32.0),
			Vector2(33.3, 29.0),
		]
		var west_channel_pinched := false
		for obs_v in live_obs:
			if not (obs_v is Dictionary):
				continue
			var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
			if poly.size() < 3:
				continue
			for xp in west_channel_probes:
				if SensorSuite.circle_polygon_distance(xp.x, xp.y, 0.0, poly) < 5.8 + cov_inf:
					west_channel_pinched = true
					break
			if west_channel_pinched:
				break
		if west_channel_pinched:
			var south_probes: Array[Vector2] = [
				Vector2(16.6, 9.0),
				Vector2(22.0, 9.0),
				Vector2(28.0, 9.0),
				Vector2(33.5, 11.0),
				Vector2(35.5, 14.0),
			]
			var south_clear := true
			for obs_v in live_obs:
				if not (obs_v is Dictionary):
					continue
				var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
				if poly.size() < 3:
					continue
				for sp in south_probes:
					if SensorSuite.circle_polygon_distance(sp.x, sp.y, 0.0, poly) < 6.5 + cov_inf:
						south_clear = false
						break
				if not south_clear:
					break
			if south_clear and not _is_oracle_free() and layout != null:
				for h in layout.get_human_discs():
					var hc := Vector2(float(h.get("cx_in", 0.0)), float(h.get("cy_in", 0.0)))
					var hr := float(h.get("radius_in", 5.0)) + 5.5 + cov_inf
					for sp in south_probes:
						if sp.distance_to(hc) < hr:
							south_clear = false
							break
					if not south_clear:
						break
			use_south_exit = south_clear

	var robot_w := 10.0
	if cfg != null:
		robot_w = float(cfg.evaluate_gates().get("overall_width_in", 10.0))
	var exit_gate := GATE
	var gate_blocker_xmax := -INF
	for obs_v in live_obs:
		if not (obs_v is Dictionary):
			continue
		var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
		if poly.size() < 3:
			continue
		if SensorSuite.circle_polygon_distance(GATE.x, GATE.y, 0.0, poly) < 0.5 * robot_w + 0.25 + cov_inf:
			var ox_min := INF
			var ox_max := -INF
			var oy_min := INF
			var oy_max := -INF
			for p in poly:
				ox_min = minf(ox_min, p.x)
				ox_max = maxf(ox_max, p.x)
				oy_min = minf(oy_min, p.y)
				oy_max = maxf(oy_max, p.y)
			if ox_min < 30.0 and oy_min < GATE.y + 1.5 + cov_inf and oy_max > GATE.y - 1.5 - cov_inf:
				gate_blocker_xmax = maxf(gate_blocker_xmax, ox_max)
	if is_finite(gate_blocker_xmax):
		var max_gate_x := maxf(GATE.x, 44.0 - 0.5 * robot_w - 0.25)
		var max_gate_x_cov := maxf(GATE.x, max_gate_x - cov_inf)
		var desired_gate_x := gate_blocker_xmax + 0.5 * robot_w + 0.35 + cov_inf
		if desired_gate_x <= max_gate_x_cov:
			exit_gate = Vector2(clampf(desired_gate_x, GATE.x, max_gate_x_cov), GATE.y)
		else:
			exit_gate = Vector2(clampf(0.5 * (gate_blocker_xmax + 44.0), GATE.x, max_gate_x), GATE.y)

	var merge_pts: Array = [
		Vector2(31.0, 39.25),
		Vector2(34.0, 36.5),
		Vector2(35.8, 33.0),
		Vector2(exit_gate.x, 29.0),
		exit_gate,
	]
	if pico2_loop and not merge_blocked:
		# Wider north-east arc clear of pit divider top corner (28.0, 31.98) under 200 Hz DriveShaper yaw ramp
		merge_pts = [
			Vector2(31.5, 39.6),
			Vector2(35.2, 37.0),
			Vector2(36.8, 32.8),
			Vector2(exit_gate.x, 28.5),
			exit_gate,
		]
	elif merge_blocked:
		merge_pts = [
			Vector2(30.5, 39.25),
			Vector2(33.3, 36.5),
			Vector2(33.3, 25.5),
			exit_gate,
		]

	var waypoints: Array = []
	if pose_in.x < PIT_LANE_X - 2.0:
		var exit_start := Vector2(maxf(float(box["x0"]) + 7.6, pose_in.x), exit_y)
		waypoints.append(exit_start)
		waypoints.append(Vector2(PIT_LANE_X, exit_y))
	else:
		waypoints.append(Vector2(PIT_LANE_X, clampf(pose_in.y, 7.0, 39.25)))
	if use_south_exit:
		waypoints.append(Vector2(PIT_LANE_X, 9.0))
		waypoints.append(Vector2(28.0, 9.0))
		waypoints.append(Vector2(34.0, 11.0))
		waypoints.append(Vector2(exit_gate.x, 16.0))
		waypoints.append(exit_gate)
	elif pico2_loop:
		waypoints.append(Vector2(PIT_LANE_X, 36.5))
		waypoints.append(Vector2(19.2, 39.6))
		waypoints.append(Vector2(25.5, 39.8))
		waypoints.append_array(merge_pts)
	else:
		waypoints.append(Vector2(PIT_LANE_X, 39.25))
		waypoints.append(Vector2(24.0, 39.25))
		waypoints.append_array(merge_pts)

	var from_box_pts := polyline(waypoints)
	var new_r: Variant = _make_route(from_box_pts)
	routes["EXIT_PIT"] = new_r
	if route_name == "EXIT_PIT" and new_r != null:
		route_index = new_r.nearest(pose_in.x, pose_in.y, 0, new_r.pts.size())
		route_done = false


func should_dynamic_replan_pit(phase_name: String, pose_in: Vector3, vmap_ver: int, t_s: float) -> bool:
	if phase_name == "EXIT_PIT":
		if not exit_pit_replanned:
			return true
		if (
			(t_s - last_pit_replan_t) >= 0.80
			and vmap_ver != last_pit_replan_vmap_ver
			and pose_in.x >= 16.0
			and pose_in.x <= 34.5
			and not route_done
		):
			return true
		return false
	if phase_name in ["TO_PIT", "PARK"]:
		if not to_pit_replanned:
			return true
		if (
			(t_s - last_pit_replan_t) >= 0.80
			and vmap_ver != last_pit_replan_vmap_ver
			and pose_in.x >= 15.5
			and not route_done
			and (pit_stage.is_empty() or pit_stage == "approach")
		):
			return true
		return false
	return false


func rebuild_to_pit_route(phase_name: String, pose_in: Vector3, live_obs: Array, ekf_cov_xy_trace: float = 0.0) -> void:
	last_ekf_cov_xy_trace = maxf(0.0, ekf_cov_xy_trace) if is_finite(ekf_cov_xy_trace) else 0.0
	var cov_inf := SensorSuite.compute_cov_clearance_inflate_in(ekf_cov_xy_trace)
	last_cov_inflate_in = cov_inf
	if pose_in.x < 26.0:
		var cg_in := _get_pit_corner_and_goal(phase_name)
		var c_in: Vector2 = cg_in[0]
		var g_in: Vector2 = cg_in[1]
		var y_lo := minf(pose_in.y, c_in.y) - 2.0 - cov_inf
		var y_hi := maxf(pose_in.y, c_in.y) + 2.0 + cov_inf
		var max_obs_x := -INF
		for obs_v in live_obs:
			if not (obs_v is Dictionary):
				continue
			var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
			if poly.size() < 3:
				continue
			var ox0 := INF
			var ox1 := -INF
			var oy0 := INF
			var oy1 := -INF
			for p in poly:
				ox0 = minf(ox0, p.x)
				ox1 = maxf(ox1, p.x)
				oy0 = minf(oy0, p.y)
				oy1 = maxf(oy1, p.y)
			if ox0 < PIT_LANE_X and oy1 >= y_lo and oy0 <= y_hi and ox1 > PIT_LANE_X - 5.5 - cov_inf:
				max_obs_x = maxf(max_obs_x, ox1)
		if is_finite(max_obs_x):
			var shift_x := clampf(max_obs_x + 5.6 + cov_inf, PIT_LANE_X, 20.8)
			if shift_x > PIT_LANE_X + 0.4 or stall_spot_count >= 2:
				to_pit_detour_active = true
				var pit_pts := polyline([
					Vector2(pose_in.x, pose_in.y),
					Vector2(shift_x, pose_in.y),
					Vector2(shift_x, c_in.y),
					c_in,
					g_in,
				])
				var pit_r: Variant = _make_route(pit_pts)
				routes[phase_name] = pit_r
				if route_name == phase_name:
					route_index = pit_r.nearest(pose_in.x, pose_in.y, 0, pit_r.pts.size())
					route_done = false
		if phase_name == "TO_PIT" and stall_spot_count >= 2:
			var box_st := world.get_pit_box(resolved_box) if world != null else {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0}
			var by0 := float(box_st.get("y0", 3.0))
			var by1 := float(box_st.get("y1", 15.0))
			var box_obs_y := NAN
			for obs_b in live_obs:
				if not (obs_b is Dictionary):
					continue
				var bd := obs_b as Dictionary
				var bx := float(bd.get("cx_in", 99.0))
				var by := float(bd.get("cy_in", 99.0))
				if bx < 16.5 and by >= by0 - 2.0 and by <= by1 + 2.0:
					box_obs_y = by
					break
			if is_finite(box_obs_y):
				var box_mid := 0.5 * (by0 + by1)
				var alt_y := clampf(by1 - 3.6 if box_obs_y <= box_mid else by0 + 3.6, by0 + 3.0, by1 - 3.0)
				to_pit_detour_active = true
				var alt_pts := polyline([
					Vector2(pose_in.x, pose_in.y),
					Vector2(maxf(PIT_LANE_X, pose_in.x), pose_in.y),
					Vector2(maxf(PIT_LANE_X, pose_in.x), alt_y),
					Vector2(11.5, alt_y),
				])
				var alt_r: Variant = _make_route(alt_pts)
				routes[phase_name] = alt_r
				if route_name == phase_name:
					route_index = alt_r.nearest(pose_in.x, pose_in.y, 0, alt_r.pts.size())
					route_done = false
				return
		# If stalled while approaching south entrance (x in [19.5, 26), y <= 14.5) in CCW, allow switching to north entrance.
		if not (
			(world == null or world.direction != "cw")
			and not to_pit_alt_entrance
			and stall_spot_count >= 2
			and pose_in.x >= 19.5
			and pose_in.y <= 14.5
		):
			return
	if contact_aware_lanes and world != null and world.direction == "cw":
		if to_pit_alt_entrance and pose_in.y < 24.0:
			return
		var cw_north_probes: Array[Vector2] = [
			Vector2(36.5, 29.0),
			Vector2(35.8, 33.0),
			Vector2(34.0, 36.5),
			Vector2(31.0, 39.25),
			Vector2(24.0, 39.25),
		]
		var cw_north_blocked := false
		for obs_v in live_obs:
			if not (obs_v is Dictionary):
				continue
			var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
			if poly.size() < 3:
				continue
			for np in cw_north_probes:
				if SensorSuite.circle_polygon_distance(np.x, np.y, 0.0, poly) < 6.0 + cov_inf:
					cw_north_blocked = true
					break
			if cw_north_blocked:
				break
		if not cw_north_blocked:
			return
		var cg_cw := _get_pit_corner_and_goal(phase_name)
		var c_cw: Vector2 = cg_cw[0]
		var g_cw: Vector2 = cg_cw[1]
		var cw_south_wp: Array = [
			GATE,
			Vector2(36.5, 16.0),
			Vector2(34.0, 11.0),
			Vector2(28.0, 9.0),
			Vector2(PIT_LANE_X, 9.0),
		]
		if pose_in.y > 26.0 and pose_in.x >= 30.0:
			cw_south_wp = [Vector2(pose_in.x, pose_in.y), Vector2(36.5, 29.0)] + cw_south_wp
		if absf(c_cw.y - 9.0) > 0.2:
			cw_south_wp.append(c_cw)
		cw_south_wp.append(g_cw)
		var cw_s_pts := PackedVector2Array([cw_south_wp[0] as Vector2])
		cw_s_pts.append_array(polyline(cw_south_wp))
		var cw_sr: Variant = _make_route(cw_s_pts)
		to_pit_alt_entrance = true
		routes[phase_name] = cw_sr
		if route_name == phase_name:
			route_index = cw_sr.nearest(pose_in.x, pose_in.y, 0, cw_sr.pts.size())
			route_done = false
		return
	if to_pit_alt_entrance and pose_in.y > 24.0:
		return
	var south_probes: Array[Vector2] = [
		Vector2(36.5, 18.0),
		Vector2(36.5, 16.0),
		Vector2(35.5, 14.0),
		Vector2(33.5, 11.0),
		Vector2(28.0, 9.0),
		Vector2(22.0, 9.0),
		Vector2(16.6, 9.0),
	]
	var south_blocked := false
	for obs_v in live_obs:
		if not (obs_v is Dictionary):
			continue
		var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
		if poly.size() < 3:
			continue
		for sp in south_probes:
			if SensorSuite.circle_polygon_distance(sp.x, sp.y, 0.0, poly) < 6.5 + cov_inf:
				south_blocked = true
				break
		if south_blocked:
			break
	if not south_blocked and not (stall_spot_count >= 2 and pose_in.x >= 19.5 and pose_in.y <= 14.5):
		return

	var north_door_probes: Array[Vector2] = [
		Vector2(26.5, 39.25),
		Vector2(23.0, 39.25),
	]
	for obs_v in live_obs:
		if not (obs_v is Dictionary):
			continue
		var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
		if poly.size() < 3:
			continue
		for np in north_door_probes:
			if SensorSuite.circle_polygon_distance(np.x, np.y, 0.0, poly) < 4.0 + cov_inf:
				return

	var north_merge_probes: Array[Vector2] = [
		Vector2(34.0, 36.5),
		Vector2(35.8, 33.0),
		Vector2(36.5, 29.0),
	]
	var north_merge_blocked := false
	for obs_v in live_obs:
		if not (obs_v is Dictionary):
			continue
		var poly := SensorSuite.obstacle_to_polygon(obs_v as Dictionary)
		if poly.size() < 3:
			continue
		for mp in north_merge_probes:
			if SensorSuite.circle_polygon_distance(mp.x, mp.y, 0.0, poly) < 6.5 + cov_inf:
				north_merge_blocked = true
				break
		if north_merge_blocked:
			break

	var entry_pts: Array = [
		GATE,
		Vector2(36.5, 29.0),
		Vector2(35.8, 33.0),
		Vector2(34.0, 36.5),
		Vector2(31.0, 39.25),
		Vector2(24.0, 39.25),
		Vector2(PIT_LANE_X, 39.25),
	]
	if north_merge_blocked:
		entry_pts = [
			GATE,
			Vector2(33.3, 25.5),
			Vector2(33.3, 36.5),
			Vector2(30.5, 39.25),
			Vector2(24.0, 39.25),
			Vector2(PIT_LANE_X, 39.25),
		]
	if pose_in.y < 22.0:
		var lead_pts: Array = [Vector2(pose_in.x, pose_in.y)]
		if pose_in.x < 30.0:
			lead_pts.append(Vector2(34.0, 11.0))
		lead_pts.append(Vector2(36.5, 16.0))
		entry_pts = lead_pts + entry_pts

	if not _is_oracle_free() and layout != null:
		for h in layout.get_human_discs():
			var hc := Vector2(float(h.get("cx_in", 0.0)), float(h.get("cy_in", 0.0)))
			var hr := float(h.get("radius_in", 5.0)) + 5.5 + cov_inf
			for ep in entry_pts:
				if (ep as Vector2).distance_to(hc) < hr:
					return

	var cg := _get_pit_corner_and_goal(phase_name)
	var c_pt: Vector2 = cg[0]
	var g_pt: Vector2 = cg[1]
	var waypoints: Array = entry_pts.duplicate()
	if absf(c_pt.y - 39.25) > 0.2:
		waypoints.append(c_pt)
	waypoints.append(g_pt)

	var north_pts := PackedVector2Array([waypoints[0] as Vector2])
	north_pts.append_array(polyline(waypoints))
	var new_r: Variant = _make_route(north_pts)
	to_pit_alt_entrance = true
	routes[phase_name] = new_r
	if route_name == phase_name:
		route_index = new_r.nearest(pose_in.x, pose_in.y, 0, new_r.pts.size())
		route_done = false


func needs_tight_east_exit(obs_list: Array, robot_w: float, cov_inflate_in: float = 0.0) -> bool:
	var eff_w := robot_w + 2.0 * maxf(0.0, cov_inflate_in)
	for obs in obs_list:
		var poly := SensorSuite.obstacle_to_polygon(obs)
		if poly.size() < 3:
			continue
		var xs_max := -INF
		var oy0 := INF
		var oy1 := -INF
		for p in poly:
			xs_max = maxf(xs_max, p.x)
			oy0 = minf(oy0, p.y)
			oy1 = maxf(oy1, p.y)
		if xs_max <= 75.5:
			continue
		var side := str(obs.get("side", "low" if 0.5 * (oy0 + oy1) < 24.0 else "high"))
		var band := world.corridor_y(side) if world != null else (Vector2(1.0, 23.5) if side == "low" else Vector2(24.5, 47.0))
		var best_gap := maxf(oy0 - band.x, band.y - oy1)
		if best_gap >= eff_w and best_gap < eff_w + 1.2:
			return true
	return false


func build_spans(side: String, obs_list: Array, x0: float, x1: float, robot_w: float, cov_inflate_in: float = 0.0) -> Array:
	var enforced_lanes := contact_aware_lanes and world != null and world.lane_rule == "enforced"
	var band := world.corridor_y(side) if world != null else (Vector2(1.0, 23.5) if side == "low" else Vector2(24.5, 47.0))
	if obs_list.is_empty():
		if enforced_lanes and _enforced_lock_active and _enforced_lock_side == side:
			var lock_y_empty := (8.75 if _enforced_lock_outer else 15.25) if side == "low" else (39.25 if _enforced_lock_outer else 32.75)
			lock_y_empty = clampf(lock_y_empty, band.x + 0.5 * robot_w + 0.25, band.y - 0.5 * robot_w - 0.25)
			return [{"x_near": x0, "x_far": x1, "y": lock_y_empty}]
		return []
	var cov_inf := maxf(0.0, cov_inflate_in) if is_finite(cov_inflate_in) else 0.0
	var eff_margin := CORRIDOR_MARGIN_IN + cov_inf
	var default_y := LOW_LANE if side == "low" else HIGH_LANE
	var half := 0.5 * robot_w + eff_margin
	var eastbound := x1 > x0
	var sx_lo := minf(x0, x1) - half
	var sx_hi := maxf(x0, x1) + half

	var active_obs: Array = obs_list
	if contact_aware_lanes:
		active_obs = []
		for obs in obs_list:
			var poly := SensorSuite.obstacle_to_polygon(obs)
			if poly.size() < 3:
				continue
			var ox_min := INF
			var ox_max := -INF
			for p in poly:
				ox_min = minf(ox_min, p.x)
				ox_max = maxf(ox_max, p.x)
			if ox_max >= sx_lo and ox_min <= sx_hi:
				active_obs.append(obs)
		if active_obs.is_empty():
			if enforced_lanes and _enforced_lock_active and _enforced_lock_side == side:
				var lock_y_act := (8.75 if _enforced_lock_outer else 15.25) if side == "low" else (39.25 if _enforced_lock_outer else 32.75)
				lock_y_act = clampf(lock_y_act, band.x + 0.5 * robot_w + 0.25, band.y - 0.5 * robot_w - 0.25)
				return [{"x_near": x0, "x_far": x1, "y": lock_y_act}]
			return []

	var is_round_chassis := cfg != null and cfg.chassis_shape == "round"
	if controller_mode == "sensed_recovery" and not contact_aware_lanes:
		var wide_y := widest_open_band(band, active_obs, robot_w, eff_margin)
		if not is_finite(wide_y) and cov_inf > 0.0:
			wide_y = widest_open_band(band, active_obs, robot_w, CORRIDOR_MARGIN_IN)
		if is_finite(wide_y):
			return [{"x_near": x0, "x_far": x1, "y": wide_y}]
	elif enforced_lanes:
		# Strictly enforce GM2 straightaway white-stripe exclusion (y=11.98 on low, y=36.02 on high):
		# keep robot centerline inside one constant sub-band across [x0, x1] with explicit standoff from the stripe,
		# and NEVER fall through to line-crossing per-obstacle S-curves.
		var sub_bands: Array[Vector2] = []
		var stripe_buf := minf(0.85, 0.5 * cov_inf)
		var inner_pref := Vector2(minf(16.2, 14.35 + stripe_buf), minf(band.y, 17.0)) if side == "low" else Vector2(maxf(band.x, 31.0), maxf(31.8, 33.65 - stripe_buf))
		var outer_pref := Vector2(maxf(band.x, 8.25), maxf(8.45, 9.65 - stripe_buf)) if side == "low" else Vector2(minf(39.55, 38.35 + stripe_buf), minf(band.y, 39.75))
		var inner_sb := Vector2(13.95, minf(band.y, 17.35)) if side == "low" else Vector2(maxf(band.x, 30.65), 34.05)
		var outer_sb := Vector2(maxf(band.x, 7.65), 10.05) if side == "low" else Vector2(37.95, minf(band.y, 40.35))
		if _enforced_lock_active and _enforced_lock_side == side:
			sub_bands.append(outer_pref if _enforced_lock_outer else inner_pref)
			sub_bands.append(outer_sb if _enforced_lock_outer else inner_sb)
		else:
			sub_bands.append(inner_pref)
			sub_bands.append(outer_pref)
			sub_bands.append(inner_sb)
			sub_bands.append(outer_sb)
		var best_enf_y := NAN
		var best_enf_span := -1.0
		for sb in sub_bands:
			var iv := widest_open_band_interval_in_lane(band, sb, active_obs, robot_w, eff_margin)
			if iv.x > iv.y and cov_inf > 0.0:
				iv = widest_open_band_interval_in_lane(band, sb, active_obs, robot_w, CORRIDOR_MARGIN_IN)
			if iv.x > iv.y:
				iv = widest_open_band_interval_in_lane(band, sb, active_obs, robot_w, 0.05)
			if iv.x <= iv.y:
				var span_w := iv.y - iv.x
				# Do not let wall_pad + cov_inf push enforced centerline flush against the white stripe (10.70/13.25/34.75/37.30)
				var wall_cap := minf(cov_inf, 0.35 * span_w)
				var cand_y := wall_safe_interval_center(band, iv, robot_w, is_round_chassis, wall_cap)
				cand_y = clampf(cand_y, sb.x, sb.y)
				if span_w > best_enf_span + 0.15:
					best_enf_span = span_w
					best_enf_y = cand_y
		if not is_finite(best_enf_y):
			# Fallback when obstacles pinch both lanes: pick the single constant straightaway y
			# inside a legal sub-band that maximizes clearance to obstacles without crossing the stripe.
			var best_clear := -INF
			var half_w := 0.5 * robot_w + CORRIDOR_MARGIN_IN
			var obs_polys: Array[PackedVector2Array] = []
			for o in active_obs:
				var op := SensorSuite.obstacle_to_polygon(o)
				if op.size() >= 3:
					obs_polys.append(op)
			for sb in sub_bands:
				var lo_c := maxf(band.x + half_w, sb.x)
				var hi_c := minf(band.y - half_w, sb.y)
				if lo_c > hi_c:
					var mid_fb := clampf(0.5 * (band.x + band.y), sb.x, sb.y)
					lo_c = mid_fb
					hi_c = mid_fb
				for step_k in range(7):
					var y_try := lerpf(lo_c, hi_c, float(step_k) / 6.0)
					var min_d := INF
					for op in obs_polys:
						var oy0 := INF
						var oy1 := -INF
						for pt in op:
							oy0 = minf(oy0, pt.y)
							oy1 = maxf(oy1, pt.y)
						var dy_clear := maxf(oy0 - (y_try + 0.5 * robot_w), (y_try - 0.5 * robot_w) - oy1)
						min_d = minf(min_d, dy_clear)
					if min_d > best_clear:
						best_clear = min_d
						best_enf_y = y_try
		if is_finite(best_enf_y):
			return [{"x_near": x0, "x_far": x1, "y": best_enf_y}]
	elif contact_aware_lanes and active_obs.size() >= 2:
		var any_flipped := false
		for obs_f in active_obs:
			if bool(lane_flip_ids.get(str(obs_f.get("id", "")), false)):
				any_flipped = true
				break
		var wide_iv := Vector2(1.0, -1.0)
		var wide_used_fallback := false
		if not any_flipped:
			wide_iv = widest_open_band_interval(band, active_obs, robot_w, eff_margin)
			if wide_iv.x > wide_iv.y and cov_inf > 0.0:
				wide_iv = widest_open_band_interval(band, active_obs, robot_w, CORRIDOR_MARGIN_IN)
			if wide_iv.x > wide_iv.y:
				wide_iv = widest_open_band_interval(band, active_obs, robot_w, 0.05)
				wide_used_fallback = true
		if wide_iv.x <= wide_iv.y:
			var safe_y := (0.5 * (wide_iv.x + wide_iv.y)) if wide_used_fallback else wall_safe_interval_center(band, wide_iv, robot_w, is_round_chassis, cov_inf)
			var outer_pad := 0.25 if (is_round_chassis and robot_w < 9.5) else 1.5
			var wall_lo := band.x + 0.5 * robot_w + (outer_pad if side == "low" else 0.15)
			var wall_hi := band.y - 0.5 * robot_w - (0.15 if side == "low" else outer_pad)
			if safe_y >= wall_lo and safe_y <= wall_hi:
				var all_xmin := INF
				var all_xmax := -INF
				for obs in active_obs:
					for p in SensorSuite.obstacle_to_polygon(obs):
						all_xmin = minf(all_xmin, p.x)
						all_xmax = maxf(all_xmax, p.x)
				if is_finite(all_xmin) and is_finite(all_xmax):
					var span_near := (all_xmin - half) if eastbound else (all_xmax + half)
					var span_far := (all_xmax + half) if eastbound else (all_xmin - half)
					return [{"x_near": span_near, "x_far": span_far, "y": safe_y}]

	var entries: Array = []
	for obs in active_obs:
		var poly := SensorSuite.obstacle_to_polygon(obs)
		if poly.size() < 3:
			continue
		var xs_min := INF
		var xs_max := -INF
		for p in poly:
			xs_min = minf(xs_min, p.x)
			xs_max = maxf(xs_max, p.x)
		var x_near := (xs_min - half) if eastbound else (xs_max + half)
		var x_far := (xs_max + half) if eastbound else (xs_min - half)
		var lane_y := pick_lane_y(band, poly, default_y, robot_w, eff_margin)
		if contact_aware_lanes:
			var free_ivs := free_center_intervals(band, poly, robot_w, eff_margin)
			var used_tight_fallback := false
			var used_ultra_tight := false
			if free_ivs.is_empty() and cov_inf > 0.0:
				free_ivs = free_center_intervals(band, poly, robot_w, CORRIDOR_MARGIN_IN)
			if free_ivs.is_empty():
				free_ivs = free_center_intervals(band, poly, robot_w, 0.05)
				used_tight_fallback = true
			if free_ivs.is_empty() and is_round_chassis and robot_w < 9.5 and not _is_oracle_free():
				free_ivs = free_center_intervals(band, poly, robot_w, 0.005, 0.075)
				used_tight_fallback = not free_ivs.is_empty()
				used_ultra_tight = used_tight_fallback
			var flip := bool(lane_flip_ids.get(str(obs.get("id", "")), false))
			if free_ivs.is_empty():
				var obs_w := maxf(float(obs.get("width_in", 8.2)), float(obs.get("length_in", 8.55)))
				var is_cw_dir := world != null and world.direction == "cw"
				var lc_base := (0.45 if (is_cw_dir or is_round_chassis) else 0.85) if (obs_w <= 6.5 and not _is_oracle_free()) else CORRIDOR_MARGIN_IN
				var lc_margin := minf(lc_base + cov_inf, maxf(lc_base, 0.5 * (band.y - band.x - robot_w) - 0.05))
				lane_y = least_contact_lane_y(band, poly, robot_w, lc_margin, flip)
			elif flip and free_ivs.size() >= 2:
				var best_idx := 0
				for fi in range(1, free_ivs.size()):
					if (free_ivs[fi].y - free_ivs[fi].x) > (free_ivs[best_idx].y - free_ivs[best_idx].x):
						best_idx = fi
				var alt_idx := 1 if best_idx == 0 else 0
				for fi in range(free_ivs.size()):
					if fi != best_idx and (free_ivs[fi].y - free_ivs[fi].x) > (free_ivs[alt_idx].y - free_ivs[alt_idx].x):
						alt_idx = fi
				lane_y = wall_safe_interval_center(band, free_ivs[alt_idx], robot_w, is_round_chassis, cov_inf)
			elif flip and free_ivs.size() == 1 and stall_spot_count >= 2:
				var lc_margin_f := minf(CORRIDOR_MARGIN_IN + cov_inf, maxf(CORRIDOR_MARGIN_IN, 0.5 * (band.y - band.x - robot_w) - 0.05))
				lane_y = least_contact_lane_y(band, poly, robot_w, lc_margin_f, true)
			elif used_tight_fallback:
				if is_round_chassis and robot_w < 9.5:
					var best_tf: Vector2 = free_ivs[0]
					for iv_tf in free_ivs:
						if (iv_tf.y - iv_tf.x) > (best_tf.y - best_tf.x):
							best_tf = iv_tf
					var wall_pad_tf := 0.075 if used_ultra_tight else 0.16
					var wall_lo_tf := band.x + 0.5 * robot_w + wall_pad_tf
					var wall_hi_tf := band.y - 0.5 * robot_w - wall_pad_tf
					lane_y = clampf(0.5 * (best_tf.x + best_tf.y), maxf(best_tf.x, wall_lo_tf), minf(best_tf.y, wall_hi_tf))
					if maxf(best_tf.x, wall_lo_tf) > minf(best_tf.y, wall_hi_tf):
						lane_y = best_tf.y if (best_tf.y < wall_lo_tf) else best_tf.x
				else:
					lane_y = widest_interval_center(free_ivs)
			elif is_round_chassis and robot_w < 9.5 and active_obs.size() >= 2:
				var best_iv_r: Vector2 = free_ivs[0]
				for iv_r in free_ivs:
					if (iv_r.y - iv_r.x) > (best_iv_r.y - best_iv_r.x):
						best_iv_r = iv_r
				var band_mid := 0.5 * (band.x + band.y)
				var iv_span := best_iv_r.y - best_iv_r.x
				if iv_span > 1.0:
					var pad_r := minf(1.65, 0.5 * iv_span)
					lane_y = clampf(band_mid, best_iv_r.x + pad_r, best_iv_r.y - pad_r)
				else:
					lane_y = wall_safe_interval_center(band, best_iv_r, robot_w, true, cov_inf)
			else:
				lane_y = wall_safe_widest_center(band, free_ivs, robot_w, is_round_chassis, cov_inf)
		entries.append({
			"sort_key": xs_min if eastbound else -xs_min,
			"x_near": x_near,
			"x_far": x_far,
			"y": lane_y,
			"poly": poly,
		})

	entries.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return float(a["sort_key"]) < float(b["sort_key"]))
	return entries


static func widest_open_band_interval_in_lane(
	band: Vector2,
	lane_center_bounds: Vector2,
	obs_list: Array,
	robot_w: float,
	margin: float
) -> Vector2:
	var half := 0.5 * robot_w + margin
	var lo_lim := maxf(band.x + half, lane_center_bounds.x)
	var hi_lim := minf(band.y - half, lane_center_bounds.y)
	if lo_lim > hi_lim:
		return Vector2(1.0, -1.0)
	var merged: Array[Vector2] = [Vector2(lo_lim, hi_lim)]
	for obs in obs_list:
		var poly := SensorSuite.obstacle_to_polygon(obs)
		var ivs := free_center_intervals(band, poly, robot_w, margin)
		if ivs.is_empty():
			return Vector2(1.0, -1.0)
		var next_merged: Array[Vector2] = []
		for a in merged:
			for b in ivs:
				var lo := maxf(a.x, b.x)
				var hi := minf(a.y, b.y)
				if lo <= hi:
					next_merged.append(Vector2(lo, hi))
		merged = next_merged
		if merged.is_empty():
			return Vector2(1.0, -1.0)
	var best_iv := merged[0]
	for iv in merged:
		if (iv.y - iv.x) > (best_iv.y - best_iv.x):
			best_iv = iv
	return best_iv


static func free_center_intervals(band: Vector2, poly: PackedVector2Array, robot_w: float, margin: float, wall_margin: float = -1.0) -> Array[Vector2]:
	var oy0 := INF
	var oy1 := -INF
	for p in poly:
		oy0 = minf(oy0, p.y)
		oy1 = maxf(oy1, p.y)
	var half := 0.5 * robot_w + margin
	var half_w := 0.5 * robot_w + (wall_margin if wall_margin >= 0.0 else margin)
	var lo := band.x + half_w
	var hi := band.y - half_w
	var out: Array[Vector2] = []
	if oy0 - half >= lo:
		out.append(Vector2(lo, minf(hi, oy0 - half)))
	if oy1 + half <= hi:
		out.append(Vector2(maxf(lo, oy1 + half), hi))
	var valid: Array[Vector2] = []
	for iv in out:
		if iv.x <= iv.y:
			valid.append(iv)
	return valid


static func pick_lane_y(band: Vector2, poly: PackedVector2Array, default_y: float, robot_w: float, margin: float) -> float:
	var ivs := free_center_intervals(band, poly, robot_w, margin)
	var best_y := default_y
	var best_dist := INF
	for iv in ivs:
		var y := clampf(default_y, iv.x, iv.y)
		var d := absf(y - default_y)
		if d < best_dist:
			best_dist = d
			best_y = y
	return best_y


static func widest_interval_center(ivs: Array[Vector2]) -> float:
	var best := ivs[0]
	for iv in ivs:
		if (iv.y - iv.x) > (best.y - best.x):
			best = iv
	return 0.5 * (best.x + best.y)


static func wall_safe_interval_center(band: Vector2, iv: Vector2, robot_w: float, is_round: bool = false, cov_inflate_in: float = 0.0) -> float:
	var span := iv.y - iv.x
	if span < 0.25 or (is_round and robot_w < 9.5 and span < 0.70):
		return 0.5 * (iv.x + iv.y)
	var wall_pad := 0.25 if (is_round and robot_w < 9.5) else (0.75 if span >= 1.4 else (0.50 if span >= 0.60 else 0.65))
	wall_pad += maxf(0.0, cov_inflate_in)
	var pref_lo := band.x + 0.5 * robot_w + wall_pad
	var pref_hi := band.y - 0.5 * robot_w - wall_pad
	var lo := maxf(iv.x, pref_lo)
	var hi := minf(iv.y, pref_hi)
	if lo <= hi:
		return 0.5 * (lo + hi)
	if iv.y < pref_lo:
		return iv.y
	if iv.x > pref_hi:
		return iv.x
	return 0.5 * (iv.x + iv.y)


static func wall_safe_widest_center(band: Vector2, ivs: Array[Vector2], robot_w: float, is_round: bool = false, cov_inflate_in: float = 0.0) -> float:
	var best := ivs[0]
	for iv in ivs:
		if (iv.y - iv.x) > (best.y - best.x):
			best = iv
	return wall_safe_interval_center(band, best, robot_w, is_round, cov_inflate_in)


static func widest_open_band_interval(band: Vector2, obs_list: Array, robot_w: float, margin: float) -> Vector2:
	var merged: Array[Vector2] = []
	var has_merged := false
	for obs in obs_list:
		var poly := SensorSuite.obstacle_to_polygon(obs)
		var ivs := free_center_intervals(band, poly, robot_w, margin)
		if ivs.is_empty():
			return Vector2(1.0, -1.0)
		if not has_merged:
			merged = ivs
			has_merged = true
		else:
			var next_merged: Array[Vector2] = []
			for a in merged:
				for b in ivs:
					var lo := maxf(a.x, b.x)
					var hi := minf(a.y, b.y)
					if lo <= hi:
						next_merged.append(Vector2(lo, hi))
			merged = next_merged
			if merged.is_empty():
				return Vector2(1.0, -1.0)
	if merged.is_empty():
		return Vector2(1.0, -1.0)
	var best_iv := merged[0]
	for iv in merged:
		if (iv.y - iv.x) > (best_iv.y - best_iv.x):
			best_iv = iv
	return best_iv


static func least_contact_lane_y(band: Vector2, poly: PackedVector2Array, robot_w: float, margin: float, flip: bool = false) -> float:
	var half := 0.5 * robot_w + margin
	var lo := band.x + half
	var hi := band.y - half
	if lo > hi:
		return 0.5 * (band.x + band.y)
	var oy0 := INF
	var oy1 := -INF
	for p in poly:
		oy0 = minf(oy0, p.y)
		oy1 = maxf(oy1, p.y)
	var gap_below := oy0 - band.x
	var gap_above := band.y - oy1
	var pick_lo := gap_below >= gap_above
	if flip:
		pick_lo = not pick_lo
	return lo if pick_lo else hi


static func widest_open_band(band: Vector2, obs_list: Array, robot_w: float, margin: float) -> float:
	var merged: Array[Vector2] = []
	var has_merged := false
	for obs in obs_list:
		var poly := SensorSuite.obstacle_to_polygon(obs)
		var ivs := free_center_intervals(band, poly, robot_w, margin)
		if ivs.is_empty():
			return NAN
		if not has_merged:
			merged = ivs
			has_merged = true
		else:
			var next_merged: Array[Vector2] = []
			for a in merged:
				for b in ivs:
					var lo := maxf(a.x, b.x)
					var hi := minf(a.y, b.y)
					if lo <= hi:
						next_merged.append(Vector2(lo, hi))
			merged = next_merged
			if merged.is_empty():
				return NAN
	if merged.is_empty():
		return NAN
	var best_iv := merged[0]
	for iv in merged:
		if (iv.y - iv.x) > (best_iv.y - best_iv.x):
			best_iv = iv
	return 0.5 * (best_iv.x + best_iv.y)


static func cosine_blend(t: float) -> float:
	var u := clampf(t, 0.0, 1.0)
	return 0.5 * (1.0 - cos(PI * u))


static func scurve_min_poly_clearance(
	x0: float,
	sign: float,
	bl_s: float,
	bl_e: float,
	y_a: float,
	y_b: float,
	poly_a: PackedVector2Array,
	poly_b: PackedVector2Array
) -> float:
	var min_c := INF
	var span := maxf(1e-6, bl_e - bl_s)
	for k in range(13):
		var t := float(k) / 12.0
		var d := bl_s + span * t
		var x := x0 + sign * d
		var y := y_a + (y_b - y_a) * cosine_blend(t)
		var ca := SensorSuite.circle_polygon_distance(x, y, 0.0, poly_a)
		var cb := SensorSuite.circle_polygon_distance(x, y, 0.0, poly_b)
		min_c = minf(min_c, minf(ca, cb))
	return min_c


static func profile_straight(
	x0: float,
	x1: float,
	y_start: float,
	spans: Array,
	y_end: float,
	blend_in: float = 8.0,
	min_blend_in: float = 2.0,
	hold_end_dodge: bool = false,
	compact_round: bool = false,
	sensed_scurve_lead_in: float = 0.0
) -> PackedVector2Array:
	var sign := 1.0 if x1 > x0 else -1.0
	var total := absf(x1 - x0)
	var n := maxi(1, int(roundf(total / ROUTE_STEP)))
	var pts := PackedVector2Array()

	if spans.is_empty():
		for k in range(1, n + 1):
			var d := total * float(k) / float(n)
			var y_val := (y_start + (y_end - y_start) * cosine_blend(d / maxf(1e-9, total))) if hold_end_dodge else y_start
			pts.append(Vector2(x0 + sign * d, y_val))
		return pts

	var items: Array = []
	for sp in spans:
		var d_near := clampf((float(sp["x_near"]) - x0) * sign, 0.0, total)
		var d_far := clampf((float(sp["x_far"]) - x0) * sign, d_near, total)
		var sp_poly: PackedVector2Array = sp.get("poly", PackedVector2Array()) if (sp.get("poly", null) is PackedVector2Array) else PackedVector2Array()
		items.append({"near": d_near, "far": d_far, "y": float(sp["y"]), "poly": sp_poly})
	items.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return float(a["near"]) < float(b["near"]))

	var pieces: Array = []
	var prev_d := 0.0
	var prev_y := y_start
	var prev_poly := PackedVector2Array()
	var eff_y_end := y_end
	if hold_end_dodge and not items.is_empty():
		var first_y := float(items[0]["y"])
		var first_wall_hug := first_y < 7.8 or first_y > 40.2
		if float(items[0]["near"]) < (3.0 if first_wall_hug else 10.0):
			prev_y = first_y
		var last_y := float(items[items.size() - 1]["y"])
		var last_wall_hug := last_y < 7.8 or last_y > 40.2
		if total - float(items[items.size() - 1]["far"]) < (3.0 if last_wall_hug else 10.0):
			eff_y_end = last_y
	for it in items:
		var near := float(it["near"])
		var far := float(it["far"])
		var target_y := float(it["y"])
		var curr_poly: PackedVector2Array = it["poly"]
		if (
			hold_end_dodge
			and absf(target_y - prev_y) > 1.5
			and (near - prev_d) < 4.5
			and not pieces.is_empty()
		):
			var last_pc: Array = pieces[pieces.size() - 1]
			if absf(float(last_pc[2]) - float(last_pc[3])) <= 1e-6:
				var last_start := float(last_pc[0])
				var bl_s := clampf(prev_d - 2.0, last_start + 1.0, prev_d)
				var bl_e := clampf(bl_s + 7.5, bl_s + 2.0, maxf(bl_s + 2.0, far - 1.0))
				if compact_round:
					var geom_mid := 0.5 * (prev_d + near)
					var best_mid := geom_mid
					var best_hw := 2.6
					if prev_poly.size() >= 3 and curr_poly.size() >= 3:
						var base_s := clampf(geom_mid - 2.6, last_start + 1.0, prev_d)
						var base_e := clampf(geom_mid + 2.6, base_s + 2.0, maxf(base_s + 2.0, far - 1.0))
						var best_c := scurve_min_poly_clearance(x0, sign, base_s, base_e, prev_y, target_y, prev_poly, curr_poly) + 0.05
						for hw_cand in [2.6, 3.2]:
							var hwf := float(hw_cand)
							for sh_i in range(-8, 9):
								var cmid := geom_mid + float(sh_i) * 0.25
								var cs := clampf(cmid - hwf, last_start + 1.0, prev_d)
								var ce := clampf(cmid + hwf, cs + 2.0, maxf(cs + 2.0, far - 1.0))
								if ce <= far and cs >= last_start:
									var cc := scurve_min_poly_clearance(x0, sign, cs, ce, prev_y, target_y, prev_poly, curr_poly)
									if cc > best_c + 0.01:
										best_c = cc
										best_mid = cmid
										best_hw = hwf
					var mid_d := best_mid - sensed_scurve_lead_in
					bl_s = clampf(mid_d - best_hw, last_start + 1.0, prev_d)
					bl_e = clampf(mid_d + best_hw, bl_s + 2.0, maxf(bl_s + 2.0, far - 1.0))
				if bl_e <= far and bl_s >= last_start:
					last_pc[1] = bl_s
					pieces.append([bl_s, bl_e, prev_y, target_y])
					if far > bl_e:
						pieces.append([bl_e, far, target_y, target_y])
					prev_d = far
					prev_y = target_y
					prev_poly = curr_poly
					continue
		if near - prev_d < min_blend_in:
			if far > prev_d:
				pieces.append([prev_d, far, prev_y, target_y])
			prev_d = far
			prev_y = target_y
			prev_poly = curr_poly
			continue
		var bl := minf(blend_in, near - prev_d)
		var bl_start := near - bl
		if bl_start > prev_d:
			pieces.append([prev_d, bl_start, prev_y, prev_y])
		if near > bl_start:
			pieces.append([bl_start, near, prev_y, target_y])
		if far > near:
			pieces.append([near, far, target_y, target_y])
		prev_d = far
		prev_y = target_y
		prev_poly = curr_poly

	if total > prev_d:
		pieces.append([prev_d, total, prev_y, eff_y_end])
	if pieces.is_empty():
		pieces.append([0.0, total, prev_y, eff_y_end])

	for k in range(1, n + 1):
		var d := total * float(k) / float(n)
		var y_val := eff_y_end
		for pc in pieces:
			if d >= float(pc[0]) - 1e-9 and d <= float(pc[1]) + 1e-9:
				var span := maxf(1e-9, float(pc[1]) - float(pc[0]))
				y_val = float(pc[2]) + (float(pc[3]) - float(pc[2])) * cosine_blend((d - float(pc[0])) / span)
				break
		pts.append(Vector2(x0 + sign * d, y_val))

	if not hold_end_dodge:
		var exit_n := maxi(1, int(roundf(blend_in / ROUTE_STEP)))
		if pts.size() > exit_n:
			var anchor_y := pts[pts.size() - exit_n - 1].y
			for j in range(exit_n):
				var idx := pts.size() - exit_n + j
				var t := float(j + 1) / float(exit_n)
				pts[idx] = Vector2(pts[idx].x, anchor_y + (y_end - anchor_y) * cosine_blend(t))

	return pts


static func line_pts(p0: Vector2, p1: Vector2) -> PackedVector2Array:
	var n := maxi(1, int(p0.distance_to(p1) / ROUTE_STEP))
	var out := PackedVector2Array()
	for k in range(1, n + 1):
		out.append(p0.lerp(p1, float(k) / float(n)))
	return out


static func polyline(waypoints: Array) -> PackedVector2Array:
	var out := PackedVector2Array()
	for i in range(waypoints.size() - 1):
		out.append_array(line_pts(waypoints[i], waypoints[i + 1]))
	return out


static func arc_pts(center: Vector2, a0: float, a1: float) -> PackedVector2Array:
	var n := maxi(2, int(absf(a1 - a0) * R_TURN / ROUTE_STEP))
	var out := PackedVector2Array()
	for k in range(1, n + 1):
		var a := a0 + (a1 - a0) * float(k) / float(n)
		out.append(Vector2(center.x + R_TURN * cos(a), center.y + R_TURN * sin(a)))
	return out


static func arc_pts_r(center: Vector2, a0: float, a1: float, radius: float) -> PackedVector2Array:
	var n := maxi(2, int(absf(a1 - a0) * radius / ROUTE_STEP))
	var out := PackedVector2Array()
	for k in range(1, n + 1):
		var a := a0 + (a1 - a0) * float(k) / float(n)
		out.append(Vector2(center.x + radius * cos(a), center.y + radius * sin(a)))
	return out


static func quarter_ellipse_pts(center: Vector2, a0: float, a1: float, rx: float, ry: float) -> PackedVector2Array:
	if ry > rx + 1e-4:
		var dy := ry - rx
		var y_sign := 1.0 if (sin(a0) + sin(a1)) >= 0.0 else -1.0
		var x_sign := 1.0 if (cos(a0) + cos(a1)) >= 0.0 else -1.0
		var arc_center := Vector2(center.x, center.y + y_sign * dy)
		var apex := Vector2(center.x + x_sign * rx, center.y)
		var join := Vector2(center.x + x_sign * rx, center.y + y_sign * dy)
		var out_f := PackedVector2Array()
		if absf(sin(a0)) < 0.5:
			out_f.append_array(line_pts(apex, join))
			out_f.append_array(arc_pts_r(arc_center, a0, a1, rx))
		else:
			out_f.append_array(arc_pts_r(arc_center, a0, a1, rx))
			out_f.append_array(line_pts(join, apex))
		return out_f
	var r_eff := maxf(rx, ry)
	var n := maxi(2, int(absf(a1 - a0) * r_eff / ROUTE_STEP))
	var out := PackedVector2Array()
	for k in range(1, n + 1):
		var a := a0 + (a1 - a0) * float(k) / float(n)
		out.append(Vector2(center.x + rx * cos(a), center.y + ry * sin(a)))
	return out


static func choose_arc_radius(center: Vector2, east: bool, obs_list: Array, robot_w: float, allow_tight_east: bool = false, cov_inflate_in: float = 0.0) -> float:
	var candidates: Array[float] = [7.5, 8.75, 6.75]
	if (not east) or allow_tight_east:
		candidates = [7.5, 8.75, 6.75, 5.5]
	var h := 0.5 * robot_w + CORRIDOR_MARGIN_IN + maxf(0.0, cov_inflate_in)
	var zone_intervals: Array[Vector2] = []
	for obs in obs_list:
		var poly := SensorSuite.obstacle_to_polygon(obs)
		if poly.size() < 3:
			continue
		var in_zone := false
		for p in poly:
			if (p.x > center.x) if east else (p.x < center.x):
				in_zone = true
				break
		if not in_zone:
			continue
		var samples: Array[Vector2] = []
		var c_sum := Vector2.ZERO
		var n := poly.size()
		for i in range(n):
			var vi := poly[i]
			var vj := poly[(i + 1) % n]
			samples.append(vi)
			samples.append(0.5 * (vi + vj))
			c_sum += vi
		samples.append(c_sum / float(n))
		var dmin := INF
		var dmax := -INF
		for sp in samples:
			if (sp.x > center.x) if east else (sp.x < center.x):
				var d := sp.distance_to(center)
				dmin = minf(dmin, d)
				dmax = maxf(dmax, d)
		if dmin <= dmax:
			zone_intervals.append(Vector2(dmin, dmax))
	if zone_intervals.is_empty():
		return R_TURN
	var best_r := candidates[0]
	var best_cost := INF
	for cand_r in candidates:
		var cost := 0.0
		for iv in zone_intervals:
			cost += maxf(0.0, minf(cand_r + h, iv.y) - maxf(cand_r - h, iv.x))
		if cost < best_cost:
			best_cost = cost
			best_r = cand_r
	if east and not allow_tight_east and zone_intervals.size() >= 2 and best_cost > 0.5:
		var inside_cost := 0.0
		for iv in zone_intervals:
			inside_cost += maxf(0.0, minf(6.25 + h, iv.y) - maxf(6.25 - h, iv.x))
		if inside_cost + 0.15 < best_cost:
			best_r = 6.25
	return best_r


func set_route_for_phase(p: String) -> void:
	var mapping := {
		"ENTER": "ENTER",
		"LAP": "LAP",
		"TO_PIT": "TO_PIT",
		"EXIT_PIT": "EXIT_PIT",
		"PARK": "PARK",
	}
	if mapping.has(p):
		var target_name := str(mapping[p])
		if target_name != route_name or p == "LAP":
			var was_enter := (route_name == "ENTER")
			route_name = target_name
			route_index = 0
			route_done = false
			if p == "LAP" and was_enter and contact_aware_lanes and world != null and world.direction == "cw" and routes.has("LAP"):
				var lap_r: Variant = routes["LAP"]
				if not lap_r.pts.is_empty():
					route_index = lap_r.nearest(42.5, cw_merge_y, 0, mini(80, lap_r.pts.size()))
			if (p in ["TO_PIT", "PARK"]) and pit_align_entry:
				pit_stage = "approach"
			else:
				pit_stage = ""
			if p == "EXIT_PIT":
				exit_pit_replanned = false
				exit_pit_cleared_rails = false
				last_pit_replan_t = -10.0
				last_pit_replan_vmap_ver = -1
			elif p in ["TO_PIT", "PARK"]:
				to_pit_replanned = false
				to_pit_detour_active = false
				to_pit_alt_entrance = false
				last_pit_replan_t = -10.0
				last_pit_replan_vmap_ver = -1
	else:
		pit_stage = ""


func target_for_pose(pose_in: Vector3, lookahead: float = 4.0) -> Dictionary:
	if route_name.is_empty() or not routes.has(route_name):
		return {"point": Vector2(pose_in.x, pose_in.y), "remaining": 0.0}
	var r: Variant = routes[route_name]
	if r.pts.is_empty():
		return {"point": Vector2(pose_in.x, pose_in.y), "remaining": 0.0}
	var idx := clampi(route_index, 0, r.pts.size() - 1)
	var s_cur := float(r.s[idx])
	return {
		"point": r.at(s_cur + lookahead),
		"remaining": maxf(0.0, float(r.length) - s_cur),
	}


func advance_route_for_pose(pose_in: Vector3) -> void:
	if route_name.is_empty() or route_done or not routes.has(route_name):
		return
	var r: Variant = routes[route_name]
	if r.pts.is_empty():
		return
	route_index = r.nearest(pose_in.x, pose_in.y, route_index)
	if to_pit_detour_active and route_index >= maxi(0, r.pts.size() - 8):
		to_pit_detour_active = false
	var end_pt: Vector2 = r.pts[r.pts.size() - 1]
	if route_index >= r.pts.size() - 2 and Vector2(pose_in.x, pose_in.y).distance_to(end_pt) < 1.25:
		route_done = true
		to_pit_detour_active = false


func maybe_replan_sensed(pose_in: Vector3, vmap: SensorSuite.VehicleMap, t_s: float, ekf_cov_xy_trace: float = -1.0) -> void:
	var trace := last_ekf_cov_xy_trace if ekf_cov_xy_trace < 0.0 else ekf_cov_xy_trace
	var vehs := vmap.vehicles()
	var count_increased := vehs.size() > replanned_vehicle_count
	var side := "low" if pose_in.y < 24.0 else "high"
	var direction := world.direction if world != null else "ccw"
	var eastbound := (side == "low" and direction == "ccw") or (side == "high" and direction == "cw")
	var lookahead := 38.0 if sensed_precision_mode else REPLAN_LOOKAHEAD_IN
	var ahead := false
	var shifted_ahead := false
	var enable_shift_replan := sensed_precision_mode or contact_aware_lanes
	var shift_thresh_in := 0.75 if sensed_precision_mode else 1.25
	var shift_cooldown_s := 0.25 if sensed_precision_mode else 0.50
	for v in vehs:
		if str(v.get("side", "")) != side:
			continue
		var vx := float(v["cx_in"])
		var vy := float(v["cy_in"])
		var dx := (vx - pose_in.x) if eastbound else (pose_in.x - vx)
		if dx > 0.0 and dx <= lookahead:
			ahead = true
			if enable_shift_replan:
				var vid := str(v.get("id", ""))
				if not last_sensed_centers.has(vid):
					shifted_ahead = true
				else:
					var prev_p: Vector2 = last_sensed_centers[vid]
					if prev_p.distance_to(Vector2(vx, vy)) >= shift_thresh_in:
						shifted_ahead = true
	if not count_increased:
		if not enable_shift_replan or not shifted_ahead or (t_s - last_sensed_replan_t) < shift_cooldown_s:
			return
	if not ahead:
		return

	replanned_vehicle_count = vehs.size()
	last_sensed_replan_t = t_s
	last_sensed_centers.clear()
	for v in vehs:
		last_sensed_centers[str(v.get("id", ""))] = Vector2(float(v["cx_in"]), float(v["cy_in"]))
	var old_s := 0.0
	if routes.has("LAP"):
		var old_r: Variant = routes["LAP"]
		if not old_r.s.is_empty():
			old_s = float(old_r.s[clampi(route_index, 0, old_r.s.size() - 1)])
	if world != null and world.lane_rule == "enforced" and pose_in.x >= 38.0 and pose_in.x <= 86.0:
		_enforced_lock_active = true
		_enforced_lock_side = side
		_enforced_lock_outer = (pose_in.y < 11.98) if side == "low" else (pose_in.y > 36.02)
	rebuild_lap_route(vehs, trace)
	_enforced_lock_active = false
	var new_r: Variant = routes["LAP"]
	if not new_r.s.is_empty():
		var best_i := 0
		var best_diff := INF
		for i in range(new_r.s.size()):
			var diff := absf(float(new_r.s[i]) - old_s)
			if diff < best_diff:
				best_diff = diff
				best_i = i
		if contact_aware_lanes:
			route_index = new_r.nearest(pose_in.x, pose_in.y, maxi(0, best_i - 30), 60)
		else:
			route_index = best_i
		route_done = false
	replan_count += 1


func maybe_replan_sensed_cw_enter(pose_in: Vector3, vmap: SensorSuite.VehicleMap, t_s: float, ekf_cov_xy_trace: float = -1.0) -> void:
	var trace := last_ekf_cov_xy_trace if ekf_cov_xy_trace < 0.0 else ekf_cov_xy_trace
	if not contact_aware_lanes or world == null or world.direction != "cw":
		return
	if pose_in.x < 24.0 or pose_in.x > 41.5:
		return
	var vehs := vmap.vehicles()
	if vehs.is_empty():
		return
	var high_near := false
	for v in vehs:
		if str(v.get("side", "")) == "high":
			var vx := float(v["cx_in"])
			if vx >= 40.0 and vx <= 51.0:
				high_near = true
				break
	if not high_near:
		return
	if (t_s - last_sensed_replan_t) < 0.25 and vehs.size() <= replanned_vehicle_count:
		return
	rebuild_lap_route(vehs, trace)
	var new_merge_y := compute_cw_merge_y(vehs, trace)
	if absf(new_merge_y - cw_merge_y) < 0.5:
		return
	cw_merge_y = new_merge_y
	replanned_vehicle_count = vehs.size()
	last_sensed_replan_t = t_s
	var cur_p := Vector2(pose_in.x, pose_in.y)
	var mid_x := maxf(cur_p.x + 2.0, minf(39.5, 0.5 * (cur_p.x + 42.5)))
	var cw_pts := polyline([
		cur_p,
		Vector2(mid_x, lerpf(cur_p.y, cw_merge_y, 0.60)),
		Vector2(42.5, cw_merge_y),
	])
	routes["ENTER"] = _make_route(cw_pts)
	if route_name == "ENTER":
		route_index = 0
		route_done = false
	replan_count += 1


func replan_lap_after_stall(
	pose_in: Vector3,
	live_obs: Array,
	nearest_obs: Dictionary,
	nearest_dist: float,
	vmap: SensorSuite.VehicleMap,
	ekf_cov_xy_trace: float = -1.0
) -> void:
	var trace := last_ekf_cov_xy_trace if ekf_cov_xy_trace < 0.0 else ekf_cov_xy_trace
	var enforced_mid_straight := world != null and world.lane_rule == "enforced" and pose_in.x >= 38.0 and pose_in.x <= 86.0
	if not nearest_obs.is_empty() and not enforced_mid_straight:
		var obs_id := str(nearest_obs.get("id", ""))
		var obs_cx := float(nearest_obs.get("cx_in", 0.0))
		if not obs_id.is_empty() and obs_cx >= 38.0 and obs_cx <= 88.0:
			lane_flip_ids[obs_id] = not bool(lane_flip_ids.get(obs_id, false))
	var old_s := 0.0
	var old_len := 1.0
	if routes.has("LAP"):
		var old_r: Variant = routes["LAP"]
		if not old_r.s.is_empty():
			old_s = float(old_r.s[clampi(route_index, 0, old_r.s.size() - 1)])
			old_len = maxf(1.0, float(old_r.length))
	var replan_obs: Array = []
	if _is_oracle_free():
		# Zero-oracle: never prune vmap.clusters against ground-truth live_obs
		# and never inject ground-truth plush_obstacles_live into sensed replanning.
		if vmap != null:
			var sensed := vmap.vehicles()
			replanned_vehicle_count = sensed.size()
			replan_obs = sensed.duplicate()
	else:
		if not live_obs.is_empty():
			oracle_reads_count += 1
		replan_obs = live_obs.duplicate()
		if layout != null:
			for h in layout.get_human_discs():
				var hx := float(h.get("cx_in", 0.0))
				if hx >= 44.0 and hx <= 80.0:
					replan_obs.append(h)
	if enforced_mid_straight:
		var side_r := "low" if pose_in.y < 24.0 else "high"
		_enforced_lock_active = true
		_enforced_lock_side = side_r
		_enforced_lock_outer = (pose_in.y < 11.98) if side_r == "low" else (pose_in.y > 36.02)
	rebuild_lap_route(replan_obs, trace)
	_enforced_lock_active = false
	var new_r: Variant = routes.get("LAP", null)
	if new_r != null and not new_r.s.is_empty():
		var target_s := (old_s / old_len) * float(new_r.length)
		var est_i := 0
		var best_diff := INF
		for i in range(new_r.s.size()):
			var diff := absf(float(new_r.s[i]) - target_s)
			if diff < best_diff:
				best_diff = diff
				est_i = i
		var on_divider_x := pose_in.x >= 42.0 and pose_in.x <= 82.0
		var lo_i := maxi(0, est_i - 35)
		var hi_i := mini(new_r.pts.size() - 1, est_i + 35)
		var best_idx := -1
		var best_d2 := INF
		for i in range(lo_i, hi_i + 1):
			var pt: Vector2 = new_r.pts[i]
			if on_divider_x and (pt.y - 24.0) * (pose_in.y - 24.0) < -1.0:
				continue
			var d2 := (pt.x - pose_in.x) * (pt.x - pose_in.x) + (pt.y - pose_in.y) * (pt.y - pose_in.y)
			if d2 < best_d2:
				best_d2 = d2
				best_idx = i
		route_index = best_idx if best_idx >= 0 else int(new_r.nearest(pose_in.x, pose_in.y, maxi(0, est_i - 20), 40))
		if stall_spot_count >= 2 and new_r.pts.size() > 20 and route_index < new_r.pts.size() - 18:
			var max_skip := 10 * mini(stall_spot_count - 1, 2)
			var lim := mini(route_index + max_skip, new_r.pts.size() - 12)
			var cur_side := signf(pose_in.y - 24.0)
			var is_enf_skip := world != null and world.lane_rule == "enforced"
			var adv := route_index
			var cur_stripe_y := 11.98 if pose_in.y < 24.0 else 36.02
			while adv < lim:
				var nxt: Vector2 = new_r.pts[adv + 1]
				if is_enf_skip and nxt.x >= 43.5 and nxt.x <= 80.5 and (nxt.y - cur_stripe_y) * (pose_in.y - cur_stripe_y) < 0.0:
					break
				if on_divider_x and (nxt.y - 24.0) * cur_side < 0.0:
					break
				var la_pt: Vector2 = new_r.at(float(new_r.s[adv + 1]) + 4.0)
				if is_enf_skip and la_pt.x >= 43.5 and la_pt.x <= 80.5 and (la_pt.y - cur_stripe_y) * (pose_in.y - cur_stripe_y) < 0.0:
					break
				if (la_pt.y - 24.0) * cur_side < 0.0 and (on_divider_x or (la_pt.x >= 41.0 and la_pt.x <= 84.5)):
					break
				adv += 1
			route_index = adv
		route_done = false
