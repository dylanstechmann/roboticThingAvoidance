class_name MissionExchangeSm
extends RefCounted

const EXCHANGE_S := 8.0
const EXCHANGE_BUDGET_S := 20.0
const EXCHANGE_TILT_ABORT_DEG := 12.0
const BLUE_BACKOFF_S := 0.6
const BLUE_ACQUIRE_HOLD_S := 0.25
const POCKET_SEATED_DEBOUNCE_S := 0.035
const FORK_POCKET_OFFSET_IN := 0.082 * RobotConfig.M_TO_IN
const BLUE_STAGE_X_IN := 15.2
const PIT_STAGE_BACKOFF_X_IN := 16.5
const PIT_LANE_X := 16.6
const MIN_DRIVE_CMD := 0.12

var world: RulesetWorld = null
var cfg: RobotConfig = null

var physical_exchange: bool = true
var pit_align_entry: bool = false
var attempt_exchange: bool = true
var max_exchange_attempts: int = 2
var exchange_success_sim: bool = true
var resolved_box: int = 1
var pico2_loop: bool = false

var cruise_in_s: float = 12.0
var v_max_in_s: float = 15.0
var w_max_rad_s: float = 2.5
var a_max_in_s2: float = 24.0

var exchange_started_s: float = -1.0
var exchange_attempt: int = 0
var align_retries: int = 0
var exchange_result: String = ""
var exchange_subphase: String = "none"
var subphase_t: float = 0.0
var align_tine_touch_s: float = 0.0
var _pocket_seated_hold_s: float = 0.0
var blue_close_reason: String = ""
var blue_retry_reason: String = ""
var park_y_alt_offset_in: float = 0.0
var _park_y_alt_step: int = 0
var _park_enter_restarts: int = 0
var exchange_drop_anchor_in: Vector2 = Vector2.ZERO

var red_tire_carried: bool = true
var red_dropped: bool = false
var red_drop_location: String = "none"
var red_tire_last_pos_in: Vector2 = Vector2.ZERO

var blue_tire_carried: bool = false
var blue_acquired: bool = false
var blue_source_location: String = "none"
var blue_revoked: bool = false
var _blue_carry_hold_s: float = 0.0
var oracle_reads_count: int = 0
var referee_reads_count: int = 0


func configure(p_world: RulesetWorld, p_cfg: RobotConfig, opts: Dictionary) -> void:
	world = p_world
	cfg = p_cfg
	physical_exchange = bool(opts.get("physical_exchange", physical_exchange))
	pit_align_entry = bool(opts.get("pit_align_entry", pit_align_entry))
	attempt_exchange = bool(opts.get("attempt_exchange", attempt_exchange))
	max_exchange_attempts = int(opts.get("max_exchange_attempts", max_exchange_attempts))
	exchange_success_sim = bool(opts.get("exchange_success", exchange_success_sim))
	resolved_box = int(opts.get("resolved_box", resolved_box))
	cruise_in_s = float(opts.get("cruise_in_s", cruise_in_s))
	v_max_in_s = float(opts.get("v_max_in_s", v_max_in_s))
	w_max_rad_s = float(opts.get("w_max_rad_s", w_max_rad_s))
	a_max_in_s2 = float(opts.get("a_max_in_s2", a_max_in_s2))
	pico2_loop = bool(opts.get("pico2_loop", pico2_loop))


func reset_state(start_c: Vector2) -> void:
	exchange_started_s = -1.0
	exchange_attempt = 0
	align_retries = 0
	exchange_result = ""
	exchange_subphase = "none"
	subphase_t = 0.0
	align_tine_touch_s = 0.0
	_pocket_seated_hold_s = 0.0
	blue_close_reason = ""
	blue_retry_reason = ""
	park_y_alt_offset_in = 0.0
	_park_y_alt_step = 0
	_park_enter_restarts = 0
	exchange_drop_anchor_in = Vector2.ZERO

	var has_pickup := cfg.has_pickup if cfg != null else true
	red_tire_carried = has_pickup and physical_exchange
	red_dropped = false
	red_drop_location = "none"
	red_tire_last_pos_in = start_c

	blue_tire_carried = false
	blue_acquired = false
	blue_source_location = "none"
	blue_revoked = false
	_blue_carry_hold_s = 0.0
	oracle_reads_count = 0
	referee_reads_count = 0


func _mech_id() -> String:
	return cfg.mechanism_id if cfg != null else "fork_and_54mm_gate"


func _true_assigned_box() -> int:
	return world.assigned_box if world != null else resolved_box


func advance_park_y_alt_offset() -> float:
	# Cycle lateral parking offset across the unobstructed half of the 12 in pit box
	# when a displaced plush obstacle blocks the nominal park lane (keeping within
	# box_cy +/- 2.45 in so valid >= 84% overlap remains achievable).
	var seq: Array[float] = [4.4, 2.2, 3.6, -0.4]
	park_y_alt_offset_in = seq[_park_y_alt_step % seq.size()]
	_park_y_alt_step += 1
	return park_y_alt_offset_in


func pit_corner_and_goal(phase_name: String) -> Array:
	var box := {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0, "center_in": Vector2(7.0, 9.0)}
	if world != null:
		var found := world.get_pit_box(resolved_box)
		if not found.is_empty():
			box = found
	var box_cy := 0.5 * (float(box["y0"]) + float(box["y1"]))
	if pit_align_entry:
		if phase_name == "TO_PIT" and attempt_exchange and physical_exchange and (cfg == null or cfg.has_pickup):
			var drop_x := float(box["x0"]) + 10.8
			var compact_round := cfg != null and cfg.chassis_shape == "round" and cfg.chassis_width_in < 9.5
			var is_bare_mech := cfg != null and (cfg.mechanism_id == "bore_mandrel_fork" or cfg.mechanism_id == "beveled_wedge_roller_scoop")
			var is_mandrel := cfg != null and cfg.mechanism_id == "bore_mandrel_fork"
			var wall_y1 := (world.walls_inner_in.position.y + world.walls_inner_in.size.y) if world != null else 47.0
			var half_w := 0.5 * (cfg.chassis_width_in if cfg != null else 10.0)
			var mandrel_drop_y := minf(box_cy + 2.75, wall_y1 - half_w - 0.75)
			var drop_y := mandrel_drop_y if is_mandrel else ((box_cy + 1.5) if (resolved_box != 3 or compact_round or is_bare_mech) else minf(box_cy + 0.25, 39.25))
			return [Vector2(PIT_LANE_X, drop_y), Vector2(drop_x, drop_y)]
		if phase_name == "PARK":
			var wide_scoop := cfg != null and cfg.mechanism_id == "compliant_roller_scoop" and resolved_box != 3
			var base_park_y := (box_cy - 0.5) if wide_scoop else (box_cy - 2.0)
			var wall_y0_pk := world.walls_inner_in.position.y if world != null else 1.0
			var wall_y1_pk := (world.walls_inner_in.position.y + world.walls_inner_in.size.y) if world != null else 47.0
			var half_w_pk := 0.5 * (cfg.chassis_width_in if cfg != null else 10.0)
			var park_y_min := maxf(wall_y0_pk + half_w_pk + 0.35, box_cy - 2.45)
			var park_y_max := minf(wall_y1_pk - half_w_pk - 0.35, box_cy + 2.45)
			var park_y := clampf(base_park_y + park_y_alt_offset_in, park_y_min, park_y_max)
			var park_x := float(box["x0"]) + 6.4
			return [Vector2(PIT_LANE_X, park_y), Vector2(park_x, park_y)]
	var goal := Vector2(float(box["x0"]) + 7.6, box_cy)
	var corner := Vector2(PIT_LANE_X, box_cy)
	return [corner, goal]


func drive_to_pit_corner(pose_in: Vector3, c_pt: Vector2, lift: float, gate: float) -> Dictionary:
	var pos := Vector2(pose_in.x, pose_in.y)
	var d := pos.distance_to(c_pt)
	if pose_in.x < 14.2 and c_pt.x > pose_in.x + 1.5 and cos(pose_in.z) < -0.4:
		# Inside the narrow 12 in pit box facing west: back straight out east instead of wedging via 180 deg spin-in-place
		var err_back := SensorSuite.wrap_angle(PI - pose_in.z)
		return {
			"v_cmd": -0.36,
			"w_cmd": clampf(1.2 * err_back, -0.35, 0.35),
			"lift_target_m": lift,
			"gate_target_open": gate,
		}
	var alpha := SensorSuite.wrap_angle(atan2(c_pt.y - pose_in.y, c_pt.x - pose_in.x) - pose_in.z)
	var spin_thresh := deg_to_rad(45.0) if pico2_loop else deg_to_rad(60.0)
	if absf(alpha) > spin_thresh:
		var w_spin := clampf(1.4 * alpha, -0.65, 0.65) if pico2_loop else (1.0 if alpha >= 0.0 else -1.0)
		return {
			"v_cmd": 0.0,
			"w_cmd": w_spin,
			"lift_target_m": lift,
			"gate_target_open": gate,
		}
	var eff_a := minf(a_max_in_s2, 38.0) if pico2_loop else a_max_in_s2
	var v_cap := (0.38 if pico2_loop else 0.40) * cruise_in_s
	var v_in := minf(v_cap, sqrt(2.0 * eff_a * 0.5 * d) + 0.5)
	var v_cmd := maxf(MIN_DRIVE_CMD, clampf(v_in / maxf(1e-6, v_max_in_s), -1.0, 1.0))
	var w_cmd := clampf((2.0 * v_in * sin(alpha) / maxf(d, 1.5)) / maxf(1e-6, w_max_rad_s), -1.0, 1.0)
	return {
		"v_cmd": v_cmd,
		"w_cmd": w_cmd,
		"lift_target_m": lift,
		"gate_target_open": gate,
	}


func pit_entry_command(pose_in: Vector3, lift: float, gate: float, phase_name: String, pit_stage_in: String) -> Dictionary:
	var pit_stage := pit_stage_in
	var pos := Vector2(pose_in.x, pose_in.y)
	var hv := Vector2(cos(pose_in.z), sin(pose_in.z))
	var cg := pit_corner_and_goal(phase_name)
	var c_pt: Vector2 = cg[0]
	var g_pt: Vector2 = cg[1]

	if pit_stage == "approach":
		if pos.distance_to(c_pt) < 6.0:
			pit_stage = "to_corner"
		else:
			return {"cmd": {}, "pit_stage": pit_stage, "route_done": false}

	if pit_stage == "to_corner":
		var d := pos.distance_to(c_pt)
		var strict_park_alt := phase_name == "PARK" and absf(park_y_alt_offset_in) > 0.1
		var corner_reached := ((d < 1.5 and absf(pos.y - c_pt.y) < 0.75) or (d < 2.4 and absf(pos.y - c_pt.y) < 1.1 and hv.dot(c_pt - pos) < 0.0)) if strict_park_alt else (d < 1.5 or (d < 3.0 and hv.dot(c_pt - pos) < 0.0))
		if corner_reached:
			pit_stage = "align"
		else:
			return {
				"cmd": drive_to_pit_corner(pose_in, c_pt, lift, gate),
				"pit_stage": pit_stage,
				"route_done": false,
			}

	if pit_stage == "align":
		var h := atan2(g_pt.y - c_pt.y, g_pt.x - c_pt.x)
		var err := SensorSuite.wrap_angle(h - pose_in.z)
		if absf(err) < 0.08:
			pit_stage = "enter"
		else:
			var w_align := signf(err) * clampf(2.0 * absf(err), 0.35, 0.8)
			return {
				"cmd": {
					"v_cmd": 0.0,
					"w_cmd": w_align,
					"lift_target_m": lift,
					"gate_target_open": gate,
				},
				"pit_stage": pit_stage,
				"route_done": false,
			}

	if pit_stage == "enter":
		var u := (g_pt - c_pt).normalized()
		var along := (pos - c_pt).dot(u)
		var lateral := absf((pos - c_pt).cross(u))
		if lateral > 1.8:
			if phase_name == "PARK" and pos.x >= 10.2:
				_park_enter_restarts += 1
				if _park_enter_restarts >= 2:
					_park_enter_restarts = 0
					advance_park_y_alt_offset()
					cg = pit_corner_and_goal(phase_name)
					c_pt = cg[0]
			pit_stage = "to_corner"
			return {
				"cmd": drive_to_pit_corner(pose_in, c_pt, lift, gate),
				"pit_stage": pit_stage,
				"route_done": false,
			}
		var dist_g := pos.distance_to(g_pt)
		var stop_d := 0.55 if phase_name == "PARK" else 1.25
		if dist_g < stop_d:
			return {
				"cmd": {
					"v_cmd": 0.0,
					"w_cmd": 0.0,
					"lift_target_m": lift,
					"gate_target_open": gate,
				},
				"pit_stage": pit_stage,
				"route_done": true,
			}
		var t_pt := c_pt + u * minf(along + 3.0, (g_pt - c_pt).length())
		var alpha_e := SensorSuite.wrap_angle(atan2(t_pt.y - pose_in.y, t_pt.x - pose_in.x) - pose_in.z)
		var v_in_e := minf(0.4 * cruise_in_s, sqrt(2.0 * a_max_in_s2 * 0.5 * dist_g) + 0.5)
		var v_cmd_e := maxf(MIN_DRIVE_CMD, clampf(v_in_e / maxf(1e-6, v_max_in_s), -1.0, 1.0))
		var w_cmd_e := clampf((2.0 * v_in_e * sin(alpha_e) / 3.0) / maxf(1e-6, w_max_rad_s), -1.0, 1.0)
		return {
			"cmd": {
				"v_cmd": v_cmd_e,
				"w_cmd": w_cmd_e,
				"lift_target_m": lift,
				"gate_target_open": gate,
			},
			"pit_stage": pit_stage,
			"route_done": false,
		}

	return {"cmd": {}, "pit_stage": pit_stage, "route_done": false}


func _resolve_sensed_blue_target(ctx: Dictionary, box: Dictionary) -> Vector2:
	var cam_read: Dictionary = ctx.get("cam_read", {}) as Dictionary
	if cam_read.has("blue_tire_pos_in") and (cam_read["blue_tire_pos_in"] is Vector2):
		return cam_read["blue_tire_pos_in"] as Vector2
	if cam_read.has("blue_tire_est_in") and (cam_read["blue_tire_est_in"] is Vector2):
		return cam_read["blue_tire_est_in"] as Vector2
	var box_c: Vector2 = box.get("center_in", Vector2(7.0, 9.0))
	return Vector2(float(box["x0"]) + 4.5, box_c.y - 2.0)


func step_exchange_machine(ctx: Dictionary, dt: float) -> Dictionary:
	var state: Dictionary = ctx.get("state", {}) as Dictionary
	var oracle_free := bool(ctx.get("oracle_free", false))
	var pose_in: Vector3 = (ctx.get("sensed_pose_in", ctx.get("pose_in", Vector3.ZERO)) as Vector3) if oracle_free else (ctx.get("pose_in", ctx.get("sensed_pose_in", Vector3.ZERO)) as Vector3)
	var lift_m := float(ctx.get("lift_m", 0.0))
	var gate_open := float(ctx.get("gate_open", 0.0))
	var t_s := float(ctx.get("t_s", 0.0))
	var sim_v_in_s := float(ctx.get("sim_v_in_s", 0.0))
	var next_phase := str(ctx.get("phase", "EXCHANGE"))
	var out_events: Dictionary = {}

	if not physical_exchange:
		if (t_s - exchange_started_s) >= EXCHANGE_S:
			exchange_result = "done" if exchange_success_sim else "bailed out"
			out_events["exchange_done"] = t_s
			exchange_subphase = "complete"
			next_phase = "EXIT_PIT"
		return {"next_phase": next_phase, "events": out_events, "oracle_reads_count": oracle_reads_count}

	subphase_t += dt
	var box := world.get_pit_box(resolved_box) if world != null else {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0, "center_in": Vector2(7.0, 9.0)}
	var box_c: Vector2 = box.get("center_in", Vector2(7.0, 9.0))
	var tine_touch := bool(ctx.get("tine_touch", state.get("tine_touch", false)))
	var gate_touch := bool(ctx.get("gate_touch", state.get("gate_touch", false)))
	var has_pocket_sensor := bool(ctx.get("has_pocket_sensor", cfg.has_pocket_sensor if cfg != null else false))
	var pocket_detected := bool(ctx.get("pocket_sensor_detected", false))
	var pocket_seated_sensor := bool(ctx.get("pocket_sensor_seated", false))
	var pocket_range_mm := float(ctx.get("pocket_sensor_range_mm", -1.0))
	var live_tire := false
	var blue_target := Vector2.ZERO
	if oracle_free:
		live_tire = bool(ctx.get("live_physics", ctx.has("tine_touch") or state.has("tilt_deg")))
		blue_target = _resolve_sensed_blue_target(ctx, box)
	else:
		live_tire = state.has("blue_tire_in_intake")
		if state.has("blue_tire_pos_in"):
			oracle_reads_count += 1
		blue_target = state.get("blue_tire_pos_in", Vector2(float(box["x0"]) + 4.5, box_c.y - 2.0))

	var mech_id := _mech_id()
	var is_mandrel := (mech_id == "bore_mandrel_fork")
	if exchange_subphase == "lower_lift":
		if lift_m <= 0.008 or subphase_t >= 0.45:
			exchange_subphase = "open_gate"
			subphase_t = 0.0
	elif exchange_subphase == "open_gate":
		if (gate_open >= 0.90 and (not is_mandrel or subphase_t >= 0.38)) or subphase_t >= 0.50:
			if is_mandrel:
				exchange_subphase = "lift_clear_red"
				subphase_t = 0.0
			else:
				exchange_subphase = "back_off_red"
				exchange_drop_anchor_in = Vector2(pose_in.x, pose_in.y)
				subphase_t = 0.0
	elif exchange_subphase == "lift_clear_red":
		if lift_m >= 0.040 or subphase_t >= 0.55:
			exchange_subphase = "back_off_red"
			exchange_drop_anchor_in = Vector2(pose_in.x, pose_in.y)
			subphase_t = 0.0
	elif exchange_subphase == "back_off_red":
		var backed_dist := Vector2(pose_in.x, pose_in.y).distance_to(exchange_drop_anchor_in)
		if oracle_free:
			if live_tire:
				var red_throat_busy := pocket_detected if has_pocket_sensor else tine_touch
				var red_clear_sensed := ((not red_throat_busy) and (pose_in.x >= BLUE_STAGE_X_IN or backed_dist >= 3.6)) or subphase_t >= 1.35
				if red_clear_sensed:
					exchange_subphase = "stage_blue"
					subphase_t = 0.0
			else:
				if backed_dist >= 2.5 or subphase_t >= 0.65:
					red_tire_carried = false
					red_dropped = true
					var true_p: Vector3 = ctx.get("true_pose_in", pose_in) as Vector3
					red_tire_last_pos_in = Vector2(true_p.x, true_p.y) if ctx.has("true_pose_in") else exchange_drop_anchor_in
					evaluate_red_drop_credit(red_tire_last_pos_in, state)
					exchange_subphase = "align_blue"
					align_tine_touch_s = 0.0
					subphase_t = 0.0
		elif live_tire:
			var red_out := true
			if cfg != null and cfg.chassis_length_in < 9.5 and state.has("red_tire_pos_in"):
				oracle_reads_count += 1
				var local_red := SensorSuite.to_local(pose_in, state["red_tire_pos_in"] as Vector2)
				var pocket_off_r := minf(FORK_POCKET_OFFSET_IN, maxf(1.97, 0.5 * cfg.chassis_length_in - 1.732))
				red_out = local_red.x > pocket_off_r + 1.9 or absf(local_red.y) > 2.2
			if state.has("red_tire_carried"):
				oracle_reads_count += 1
			var red_clear := (not bool(state.get("red_tire_carried", false))) and (
				(pose_in.x >= BLUE_STAGE_X_IN and red_out)
				or (backed_dist >= 3.6 and red_out)
				or subphase_t >= 1.35
			)
			if red_clear:
				exchange_subphase = "stage_blue"
				subphase_t = 0.0
		else:
			if state.has("red_tire_carried"):
				oracle_reads_count += 1
			var red_released := not bool(state["red_tire_carried"]) if state.has("red_tire_carried") else (backed_dist >= 2.5 or subphase_t >= 0.65)
			if red_released:
				if not state.has("red_tire_carried"):
					red_tire_carried = false
					red_dropped = true
					red_tire_last_pos_in = exchange_drop_anchor_in
					evaluate_red_drop_credit(red_tire_last_pos_in, state)
				exchange_subphase = "align_blue"
				align_tine_touch_s = 0.0
				subphase_t = 0.0
	elif exchange_subphase == "stage_blue":
		var wall_y0_sb := world.walls_inner_in.position.y if world != null else 1.0
		var half_w_sb := 0.5 * (cfg.chassis_width_in if cfg != null else 10.0)
		var stage_y := maxf(blue_target.y, wall_y0_sb + half_w_sb + 0.35)
		var heading_err := absf(SensorSuite.wrap_angle(PI - pose_in.z))
		var staged := (
			absf(pose_in.y - stage_y) <= 0.45
			and pose_in.x >= BLUE_STAGE_X_IN - 0.5
			and pose_in.x <= PIT_STAGE_BACKOFF_X_IN + 2.0
			and heading_err <= 0.10
		)
		var stage_timeout_s := 4.4 if pico2_loop else 3.6
		if staged or subphase_t >= stage_timeout_s:
			exchange_subphase = "align_blue"
			align_tine_touch_s = 0.0
			_pocket_seated_hold_s = 0.0
			subphase_t = 0.0
	elif exchange_subphase == "align_blue":
		var dist_to_blue := Vector2(pose_in.x, pose_in.y).distance_to(blue_target)
		if oracle_free:
			if live_tire:
				var ps_close_zone := has_pocket_sensor and (not is_mandrel) and (mech_id != "beveled_wedge_roller_scoop")
				var throat_touch_now := (pocket_detected and pocket_range_mm >= 0.0 and pocket_range_mm <= 18.0) if ps_close_zone else tine_touch
				if throat_touch_now and (not gate_touch):
					align_tine_touch_s += dt
				else:
					align_tine_touch_s = 0.0
				if ps_close_zone and pocket_seated_sensor and (not gate_touch):
					_pocket_seated_hold_s += dt
				else:
					_pocket_seated_hold_s = 0.0
				var local_blue_s := SensorSuite.to_local(pose_in, blue_target)
				var pocket_off_s := FORK_POCKET_OFFSET_IN if cfg == null else minf(FORK_POCKET_OFFSET_IN, maxf(1.97, 0.5 * cfg.chassis_length_in - 1.732))
				var settled_s := (subphase_t >= 2.15 and absf(local_blue_s.y) <= 0.30 and absf(sim_v_in_s) < 0.8)
				var seated_tol_s := 0.30 if settled_s else 0.122
				var pocket_seated_s := (
					(absf(local_blue_s.x - pocket_off_s) <= 0.45 and absf(local_blue_s.y) <= 0.50)
					if is_mandrel
					else (local_blue_s.x <= pocket_off_s + seated_tol_s and absf(local_blue_s.y) <= 1.35)
				)
				var mandrel_aligned_s := is_mandrel and pocket_seated_s and absf(sim_v_in_s) < 2.0
				var mandrel_pocket_breakbeam := is_mandrel and tine_touch and (not gate_touch) and absf(sim_v_in_s) < 2.0 and subphase_t >= 0.45
				var wedge_pocket_breakbeam := (mech_id == "beveled_wedge_roller_scoop") and tine_touch and (not gate_touch) and (subphase_t >= 0.35 or (absf(local_blue_s.x - pocket_off_s) <= 0.45 and absf(local_blue_s.y) <= 1.35))
				var sustained_tine_capture := (not ps_close_zone) and (align_tine_touch_s >= 0.25) and tine_touch and (not gate_touch) and ((not is_mandrel) or absf(sim_v_in_s) < 2.0)
				var pocket_seated_debounced := (_pocket_seated_hold_s >= POCKET_SEATED_DEBOUNCE_S)
				var pocket_sensor_capture := ps_close_zone and (not gate_touch) and (pocket_seated_debounced or (align_tine_touch_s >= 0.20 and throat_touch_now and absf(sim_v_in_s) < 1.2))
				var legacy_tine_capture := (not ps_close_zone) and tine_touch and (not gate_touch) and (pocket_seated_s or settled_s or wedge_pocket_breakbeam)
				var align_timeout_s := (3.4 if pico2_loop else 2.5) + (0.8 if (ps_close_zone and pocket_detected and not pocket_seated_sensor) else 0.0)
				if pocket_sensor_capture or legacy_tine_capture or mandrel_aligned_s or mandrel_pocket_breakbeam or sustained_tine_capture:
					blue_close_reason = "pocket_sensor_seated" if pocket_sensor_capture else ("pocket_contact" if pocket_seated_s else ("settled" if settled_s else "contact_without_pocket"))
					exchange_subphase = "insert_mandrel" if is_mandrel else "close_gate"
					align_tine_touch_s = 0.0
					_pocket_seated_hold_s = 0.0
					subphase_t = 0.0
				elif subphase_t >= align_timeout_s:
					blue_retry_reason = "align_timeout"
					align_tine_touch_s = 0.0
					_pocket_seated_hold_s = 0.0
					if align_retries < 2:
						align_retries += 1
						exchange_subphase = "back_off_blue"
					else:
						exchange_result = "bailed out"
						exchange_subphase = "back_off_blue_bail"
					subphase_t = 0.0
			else:
				var pit_fx_align_s := bool(ctx.get("pit_fixture_enabled", world.pit_fixture_enabled if world != null else true))
				var pocket_off_surr_s := FORK_POCKET_OFFSET_IN if cfg == null else minf(FORK_POCKET_OFFSET_IN, maxf(1.97, 0.5 * cfg.chassis_length_in - 1.732))
				var near_surr_s := (dist_to_blue <= pocket_off_surr_s + 0.35) if (not pit_fx_align_s) else (dist_to_blue <= 2.2)
				if tine_touch or near_surr_s or subphase_t >= 2.5:
					exchange_subphase = "insert_mandrel" if is_mandrel else "close_gate"
					subphase_t = 0.0
		else:
			oracle_reads_count += 1
			var in_intake := bool(state.get("blue_tire_in_intake", false))
			if live_tire:
				var local_blue := SensorSuite.to_local(pose_in, blue_target)
				var pocket_off_in := FORK_POCKET_OFFSET_IN if cfg == null else minf(FORK_POCKET_OFFSET_IN, maxf(1.97, 0.5 * cfg.chassis_length_in - 1.732))
				var settled_in_pocket := (subphase_t >= 2.15 and absf(local_blue.y) <= 0.30 and absf(sim_v_in_s) < 0.8)
				var seated_tol_x := 0.30 if settled_in_pocket else 0.122
				if state.has("blue_tire_pos_in"):
					oracle_reads_count += 1
				var pocket_seated := (
					(absf(local_blue.x - pocket_off_in) <= 0.45 and absf(local_blue.y) <= 0.50)
					if is_mandrel
					else ((not state.has("blue_tire_pos_in")) or (local_blue.x <= pocket_off_in + seated_tol_x and absf(local_blue.y) <= 1.35))
				)
				if in_intake and pocket_seated:
					exchange_subphase = "insert_mandrel" if is_mandrel else "close_gate"
					subphase_t = 0.0
				elif subphase_t >= 2.5:
					if align_retries < 2:
						align_retries += 1
						exchange_subphase = "back_off_blue"
					else:
						exchange_result = "bailed out"
						exchange_subphase = "back_off_blue_bail"
					subphase_t = 0.0
			else:
				var pit_fx_align := bool(ctx.get("pit_fixture_enabled", world.pit_fixture_enabled if world != null else true))
				var pocket_off_surr := FORK_POCKET_OFFSET_IN if cfg == null else minf(FORK_POCKET_OFFSET_IN, maxf(1.97, 0.5 * cfg.chassis_length_in - 1.732))
				var near_surr := (dist_to_blue <= pocket_off_surr + 0.35) if (not pit_fx_align) else (dist_to_blue <= 2.2)
				if in_intake or bool(ctx.get("surrogate_intake_ok", false)) or near_surr or subphase_t >= 2.5:
					exchange_subphase = "insert_mandrel" if is_mandrel else "close_gate"
					subphase_t = 0.0
	elif exchange_subphase == "insert_mandrel":
		if lift_m <= 0.008 or subphase_t >= 0.55:
			exchange_subphase = "close_gate"
			subphase_t = 0.0
	elif exchange_subphase == "back_off_blue":
		var back_done := ((pose_in.x >= PIT_STAGE_BACKOFF_X_IN and subphase_t >= BLUE_BACKOFF_S) or subphase_t >= 1.65) if live_tire else (subphase_t >= BLUE_BACKOFF_S)
		if back_done:
			exchange_subphase = "stage_blue" if live_tire else "align_blue"
			align_tine_touch_s = 0.0
			subphase_t = 0.0
	elif exchange_subphase == "back_off_blue_bail":
		if subphase_t >= BLUE_BACKOFF_S:
			exchange_subphase = "bailed_out"
			next_phase = "EXIT_PIT"
	elif exchange_subphase == "close_gate":
		if live_tire and float(state.get("tilt_deg", 0.0)) > EXCHANGE_TILT_ABORT_DEG:
			exchange_result = "bailed out"
			exchange_subphase = "back_off_blue_bail"
			subphase_t = 0.0
		elif gate_open <= 0.10 or subphase_t >= 0.45:
			exchange_subphase = "lift_blue"
			subphase_t = 0.0
	elif exchange_subphase == "lift_blue":
		if oracle_free:
			var ps_lift_mech := has_pocket_sensor and (not is_mandrel) and (mech_id != "beveled_wedge_roller_scoop")
			var lift_has_tire := pocket_detected if ps_lift_mech else tine_touch
			if live_tire and not lift_has_tire and float(state.get("tilt_deg", 0.0)) > EXCHANGE_TILT_ABORT_DEG:
				exchange_result = "bailed out"
				exchange_subphase = "back_off_blue_bail"
				subphase_t = 0.0
			elif lift_m >= 0.035 or subphase_t >= 0.50:
				var pit_fx_on_s := bool(ctx.get("pit_fixture_enabled", world.pit_fixture_enabled if world != null else true))
				var bare_blocked_s := bool(ctx.get("surrogate_bare_floor_blocked", false))
				var surr_ok_s := exchange_success_sim and (not bare_blocked_s) and (pit_fx_on_s or bool(ctx.get("surrogate_intake_ok", false)))
				var ps_lifted_ok := lift_m >= 0.030 and pocket_detected and pocket_range_mm >= 0.0 and pocket_range_mm <= 22.0
				var sensed_acquired := (ps_lifted_ok if ps_lift_mech else tine_touch) if (live_tire and (ps_lift_mech or ctx.has("tine_touch"))) else surr_ok_s
				if sensed_acquired:
					if not live_tire:
						blue_acquired = true
						blue_tire_carried = true
						blue_revoked = false
						var true_assigned_s := _true_assigned_box()
						var src_box_s := int(state.get("blue_tire_source_box", resolved_box))
						blue_source_location = "assigned_box" if src_box_s == true_assigned_s else ("other_box" if src_box_s > 0 else "other_area")
					exchange_result = "done"
					out_events["exchange_done"] = t_s
					exchange_subphase = "complete"
					next_phase = "EXIT_PIT"
				elif exchange_attempt < max_exchange_attempts:
					exchange_attempt += 1
					if live_tire:
						align_retries = mini(align_retries + 1, 2)
						exchange_subphase = "back_off_blue"
					else:
						exchange_subphase = "open_gate"
					subphase_t = 0.0
				else:
					exchange_result = "bailed out"
					exchange_subphase = "bailed_out"
					next_phase = "EXIT_PIT"
		else:
			if state.has("blue_tire_carried"):
				oracle_reads_count += 1
			var already_carried := bool(state.get("blue_tire_carried", false))
			if live_tire and not already_carried and float(state.get("tilt_deg", 0.0)) > EXCHANGE_TILT_ABORT_DEG:
				exchange_result = "bailed out"
				exchange_subphase = "back_off_blue_bail"
				subphase_t = 0.0
			elif lift_m >= 0.035 or subphase_t >= 0.50:
				var pit_fx_on := bool(ctx.get("pit_fixture_enabled", world.pit_fixture_enabled if world != null else true))
				var bare_blocked := bool(ctx.get("surrogate_bare_floor_blocked", false))
				var surr_ok := exchange_success_sim and (not bare_blocked) and (pit_fx_on or bool(ctx.get("surrogate_intake_ok", false)))
				var acquired := bool(state.get("blue_tire_carried", surr_ok))
				if acquired:
					blue_acquired = true
					blue_tire_carried = true
					blue_revoked = false
					var src_box := int(state.get("blue_tire_source_box", resolved_box))
					var true_assigned_n := _true_assigned_box()
					blue_source_location = "assigned_box" if src_box == true_assigned_n else ("other_box" if src_box > 0 else "other_area")
					exchange_result = "done"
					out_events["exchange_done"] = t_s
					exchange_subphase = "complete"
					next_phase = "EXIT_PIT"
				elif exchange_attempt < max_exchange_attempts:
					exchange_attempt += 1
					if live_tire:
						align_retries = mini(align_retries + 1, 2)
						exchange_subphase = "back_off_blue"
					else:
						exchange_subphase = "open_gate"
					subphase_t = 0.0
				else:
					exchange_result = "bailed out"
					exchange_subphase = "bailed_out"
					next_phase = "EXIT_PIT"

	if (t_s - exchange_started_s) >= EXCHANGE_BUDGET_S and next_phase == "EXCHANGE":
		exchange_result = "bailed out"
		exchange_subphase = "bailed_out"
		next_phase = "EXIT_PIT"

	return {"next_phase": next_phase, "events": out_events, "oracle_reads_count": oracle_reads_count}


func exchange_subphase_command(ctx: Dictionary) -> Dictionary:
	var state: Dictionary = ctx.get("state", {}) as Dictionary
	var oracle_free := bool(ctx.get("oracle_free", false))
	var pose_in: Vector3 = (ctx.get("sensed_pose_in", ctx.get("pose_in", Vector3.ZERO)) as Vector3) if oracle_free else (ctx.get("pose_in", ctx.get("sensed_pose_in", Vector3.ZERO)) as Vector3)
	var box := world.get_pit_box(resolved_box) if world != null else {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0, "center_in": Vector2(7.0, 9.0)}
	var box_c: Vector2 = box.get("center_in", Vector2(7.0, 9.0))
	var blue_target := Vector2.ZERO
	var use_live_align := false
	if oracle_free:
		blue_target = _resolve_sensed_blue_target(ctx, box)
		use_live_align = bool(ctx.get("live_physics", ctx.has("tine_touch") or state.has("tilt_deg")))
	else:
		if state.has("blue_tire_pos_in"):
			oracle_reads_count += 1
		blue_target = state.get("blue_tire_pos_in", Vector2(float(box["x0"]) + 4.5, box_c.y - 2.0))
		use_live_align = state.has("blue_tire_in_intake")

	var mech_id := _mech_id()
	var is_mandrel := (mech_id == "bore_mandrel_fork")
	var is_wedge := (mech_id == "beveled_wedge_roller_scoop")
	var approach_lift := 0.048 if is_mandrel else (0.0 if is_wedge else 0.004)
	var approach_gate := 1.0 if is_mandrel else (0.82 if is_wedge else 1.0)
	var lower_lift_m := 0.0

	if exchange_subphase == "lower_lift":
		return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": lower_lift_m, "gate_target_open": 0.0}
	if exchange_subphase == "open_gate":
		return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": lower_lift_m, "gate_target_open": 1.0}
	if exchange_subphase == "lift_clear_red":
		return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": 0.048, "gate_target_open": 1.0}
	if exchange_subphase == "back_off_red":
		var err_back_r := SensorSuite.wrap_angle(PI - pose_in.z)
		var v_br := -0.32 if pico2_loop else -0.36
		return {"v_cmd": v_br, "w_cmd": clampf(1.4 * err_back_r, -0.35, 0.35), "lift_target_m": 0.048 if is_mandrel else 0.0, "gate_target_open": 1.0}
	if exchange_subphase == "back_off_blue" or exchange_subphase == "back_off_blue_bail":
		var err_back_b := SensorSuite.wrap_angle(PI - pose_in.z)
		var v_bb := -0.30 if pico2_loop else -0.34
		return {"v_cmd": v_bb, "w_cmd": clampf(1.4 * err_back_b, -0.35, 0.35), "lift_target_m": 0.048 if is_mandrel else 0.0, "gate_target_open": 1.0}
	if exchange_subphase == "stage_blue":
		var wall_y0_sc := world.walls_inner_in.position.y if world != null else 1.0
		var half_w_sc := 0.5 * (cfg.chassis_width_in if cfg != null else 10.0)
		var stage_y_cmd := maxf(blue_target.y, wall_y0_sc + half_w_sc + 0.35)
		var stage_pt := Vector2(PIT_STAGE_BACKOFF_X_IN, stage_y_cmd)
		var d_stage := Vector2(pose_in.x, pose_in.y).distance_to(stage_pt)
		var v_stage := 0.0
		var w_stage := 0.0
		var err_pi := SensorSuite.wrap_angle(PI - pose_in.z)
		if blue_target.y < 8.4:
			# Box 1 clean non-oscillating staging along x = 16.5 in clear of pit rails & south wall
			if pose_in.x < PIT_STAGE_BACKOFF_X_IN - 0.15 and absf(pose_in.y - stage_y_cmd) > 0.45:
				v_stage = -0.34
				w_stage = clampf(1.5 * err_pi, -0.35, 0.35)
			elif absf(pose_in.y - stage_y_cmd) > 0.35:
				var ang_b1 := SensorSuite.wrap_angle(atan2(stage_pt.y - pose_in.y, stage_pt.x - pose_in.x) - pose_in.z)
				if absf(ang_b1) > deg_to_rad(25.0):
					v_stage = 0.0
					w_stage = clampf(ang_b1 * 1.6, -0.60, 0.60)
				else:
					v_stage = clampf(0.18 * d_stage, 0.14, 0.24)
					w_stage = clampf(ang_b1 * 1.6, -0.50, 0.50)
			else:
				v_stage = 0.0
				w_stage = clampf(2.0 * err_pi, -0.45, 0.45) if absf(err_pi) > 0.02 else 0.0
		elif pose_in.x < PIT_STAGE_BACKOFF_X_IN - 0.15 and absf(pose_in.y - stage_y_cmd) > 0.45:
			# Ensure robot backs cleanly to x >= 16.5 in before turning laterally (prevents red-tire sweep & retry spinout)
			v_stage = -0.34
			w_stage = clampf(1.4 * err_pi, -0.35, 0.35)
		elif d_stage > 0.65 or absf(pose_in.y - stage_y_cmd) > 0.25:
			var ang_stage := SensorSuite.wrap_angle(atan2(stage_pt.y - pose_in.y, stage_pt.x - pose_in.x) - pose_in.z)
			if absf(ang_stage) > deg_to_rad(25.0):
				v_stage = 0.0
				w_stage = clampf(ang_stage * 1.6, -0.65, 0.65)
			else:
				v_stage = clampf(0.16 * d_stage, 0.12, 0.22)
				w_stage = clampf(ang_stage * 1.6, -0.55, 0.55)
		else:
			v_stage = 0.0
			w_stage = clampf(2.0 * err_pi, -0.45, 0.45) if absf(err_pi) > 0.02 else 0.0
		return {"v_cmd": v_stage, "w_cmd": w_stage, "lift_target_m": approach_lift, "gate_target_open": 1.0}
	if exchange_subphase == "align_blue":
		if use_live_align:
			var pocket_off_in := FORK_POCKET_OFFSET_IN if cfg == null else minf(FORK_POCKET_OFFSET_IN, maxf(1.97, 0.5 * cfg.chassis_length_in - 1.732))
			var retry_dx := (-0.40 if align_retries == 1 else (0.35 if align_retries >= 2 else 0.0)) if oracle_free else 0.0
			if is_mandrel:
				var goal_x_m := maxf(4.8, blue_target.x + pocket_off_in + retry_dx)
				var dx_rem := pose_in.x - goal_x_m
				if absf(dx_rem) <= 0.14:
					var lat_off_m := SensorSuite.to_local(pose_in, blue_target).y
					var lat_yaw := clampf(atan2(blue_target.y - pose_in.y, -3.2), -0.30, 0.30)
					var ang_hold := SensorSuite.wrap_angle((PI + lat_yaw) - pose_in.z)
					if subphase_t >= 1.6 and pose_in.x > 4.9:
						return {"v_cmd": 0.12, "w_cmd": clampf(ang_hold * 1.5, -0.25, 0.25), "lift_target_m": approach_lift, "gate_target_open": approach_gate}
					if absf(lat_off_m) > 0.22 or absf(ang_hold) > 0.04:
						return {"v_cmd": 0.0, "w_cmd": clampf(ang_hold * 1.8, -0.40, 0.40), "lift_target_m": approach_lift, "gate_target_open": approach_gate}
					return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": approach_lift, "gate_target_open": approach_gate}
				if dx_rem < -0.14:
					var err_pi_m := SensorSuite.wrap_angle(PI - pose_in.z)
					return {"v_cmd": clampf(dx_rem * 0.35, -0.20, -0.10), "w_cmd": clampf(err_pi_m * 1.5, -0.35, 0.35), "lift_target_m": approach_lift, "gate_target_open": approach_gate}
				var aim_x_m := pose_in.x - maxf(3.2, pose_in.x - (blue_target.x - 0.5))
				var ang_m := SensorSuite.wrap_angle(atan2(blue_target.y - pose_in.y, aim_x_m - pose_in.x) - pose_in.z)
				var v_m := 0.0 if absf(ang_m) > 0.35 else clampf(0.16 + 0.09 * dx_rem, 0.16, 0.34)
				var w_cap_m := 0.32 if dx_rem <= 2.5 else 0.55
				var w_m := clampf(ang_m * 1.6, -w_cap_m, w_cap_m)
				return {"v_cmd": v_m, "w_cmd": w_m, "lift_target_m": approach_lift, "gate_target_open": approach_gate}
			var goal_x := maxf(4.8, blue_target.x + pocket_off_in - 0.35 + retry_dx)
			var has_ps_cmd := bool(ctx.get("has_pocket_sensor", cfg.has_pocket_sensor if cfg != null else false))
			var ps_det_cmd := bool(ctx.get("pocket_sensor_detected", false))
			var ps_seat_cmd := bool(ctx.get("pocket_sensor_seated", false))
			var ps_rng_cmd := float(ctx.get("pocket_sensor_range_mm", -1.0))
			var cam_read_cmd: Dictionary = ctx.get("cam_read", {}) as Dictionary
			var cam_sees_blue := bool(cam_read_cmd.get("blue_tire_visible", false))
			if oracle_free and has_ps_cmd and (not is_wedge) and (not cam_sees_blue) and ps_det_cmd and (not ps_seat_cmd) and ps_rng_cmd >= 0.0 and ps_rng_cmd <= 75.0 and pose_in.x > 4.65:
				# Tire inside the fork throat in the camera blind zone:
				# hold straight west heading and creep gently until seated against backstop.
				var err_pi_ps := SensorSuite.wrap_angle(PI - pose_in.z)
				var v_ps := 0.16 if ps_rng_cmd <= 35.0 else 0.22
				return {"v_cmd": v_ps, "w_cmd": clampf(err_pi_ps * 1.6, -0.25, 0.25), "lift_target_m": approach_lift, "gate_target_open": approach_gate}
			if pose_in.x <= goal_x - 0.2:
				if subphase_t >= 1.5 and pose_in.x > 4.9:
					var ang_sweep := SensorSuite.wrap_angle(atan2(blue_target.y - pose_in.y, -3.2) - pose_in.z)
					return {"v_cmd": 0.14, "w_cmd": clampf(ang_sweep * 1.4, -0.30, 0.30), "lift_target_m": approach_lift, "gate_target_open": approach_gate}
				return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": approach_lift, "gate_target_open": approach_gate}
			var aim_x := pose_in.x - maxf(3.2, pose_in.x - (blue_target.x - 0.5))
			var ang_live := SensorSuite.wrap_angle(atan2(blue_target.y - pose_in.y, aim_x - pose_in.x) - pose_in.z)
			var v_live := 0.0 if absf(ang_live) > 0.38 else ((0.30 if (pose_in.x - goal_x) > 2.5 else 0.24) if is_wedge else (0.26 if (pico2_loop and (pose_in.x - goal_x) > 2.5) else (0.22 if pico2_loop else 0.28)))
			var w_cap := (0.26 if (pose_in.x - goal_x) <= 2.5 else 0.45) if pico2_loop else (0.30 if (pose_in.x - goal_x) <= 2.5 else 0.55)
			var w_live := clampf(ang_live * 1.6, -w_cap, w_cap)
			return {"v_cmd": v_live, "w_cmd": w_live, "lift_target_m": approach_lift, "gate_target_open": approach_gate}
		var ang := SensorSuite.wrap_angle(atan2(blue_target.y - pose_in.y, blue_target.x - pose_in.x) - pose_in.z)
		var v_cmd := 0.0 if absf(ang) > 0.35 else 0.30
		var w_cmd := clampf(ang * 1.5, -0.8, 0.8)
		return {"v_cmd": v_cmd, "w_cmd": w_cmd, "lift_target_m": approach_lift, "gate_target_open": approach_gate}
	if exchange_subphase == "insert_mandrel":
		return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": 0.002, "gate_target_open": 1.0}
	if exchange_subphase == "close_gate":
		return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": 0.002 if is_mandrel else (0.0 if is_wedge else 0.004), "gate_target_open": 0.0}
	if exchange_subphase == "lift_blue":
		return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": 0.050, "gate_target_open": 0.0}
	return {"v_cmd": 0.0, "w_cmd": 0.0, "lift_target_m": 0.045, "gate_target_open": 0.0}


func is_blue_carry_pending() -> bool:
	return _blue_carry_hold_s > 0.0


func update_physical_tires(
	state: Dictionary,
	pose_in: Vector3,
	laps: int,
	t_s: float,
	events_out: Dictionary,
	phase: String = "",
	dt: float = -1.0,
	allow_teleop_acquire: bool = false
) -> void:
	if not physical_exchange:
		return

	if state.has("red_tire_carried"):
		referee_reads_count += 1
		var red_now := bool(state["red_tire_carried"])
		if not red_now and (red_tire_carried or red_dropped):
			var was_dropped := red_dropped
			red_tire_carried = false
			red_dropped = true
			var fallback_pos := red_tire_last_pos_in if was_dropped else Vector2(pose_in.x, pose_in.y)
			var rpos: Vector2 = state.get("red_tire_pos_in", fallback_pos)
			red_tire_last_pos_in = rpos
			evaluate_red_drop_credit(rpos, state)

	if state.has("blue_tire_carried"):
		referee_reads_count += 1
		var blue_now := bool(state["blue_tire_carried"])
		var has_phase := not phase.is_empty()
		var exch_lift_subphase := exchange_subphase in ["none", "", "close_gate", "insert_mandrel", "lift_blue", "complete"]
		var can_acquire_blue := (
			allow_teleop_acquire
			or (not has_phase and exchange_result != "bailed out")
			or (phase == "EXCHANGE" and exch_lift_subphase and exchange_result != "bailed out")
			or (phase == "EXIT_PIT" and exchange_result != "bailed out")
		)
		if blue_now and can_acquire_blue and not blue_acquired and not blue_revoked:
			var acquired_now := false
			if dt < 0.0 or allow_teleop_acquire:
				acquired_now = true
			else:
				_blue_carry_hold_s += maxf(0.0, dt)
				var past_pit_exit := (phase == "EXIT_PIT" and pose_in.x >= PIT_LANE_X)
				acquired_now = (_blue_carry_hold_s >= BLUE_ACQUIRE_HOLD_S) or past_pit_exit
			if acquired_now:
				blue_acquired = true
				blue_tire_carried = true
				var src_box := 0
				if state.has("blue_tire_source_box"):
					src_box = int(state["blue_tire_source_box"])
				else:
					var bpos: Vector2 = state.get("blue_tire_pos_in", Vector2(pose_in.x, pose_in.y))
					src_box = pit_box_at_point(bpos)
				var true_assigned_p := _true_assigned_box()
				if src_box == true_assigned_p:
					blue_source_location = "assigned_box"
				elif src_box > 0:
					blue_source_location = "other_box"
				else:
					blue_source_location = "other_area"
		elif not blue_now:
			_blue_carry_hold_s = 0.0
			if has_phase and phase == "EXCHANGE" and exchange_result != "bailed out":
				if blue_acquired:
					blue_acquired = false
					blue_tire_carried = false
					blue_source_location = "none"
			else:
				var revoke_active := (phase != "DONE") if has_phase else (laps < 3)
				if blue_acquired and revoke_active:
					blue_tire_carried = false
					if not blue_revoked:
						blue_revoked = true
						events_out["blue_tire_dropped"] = t_s
		elif not can_acquire_blue:
			_blue_carry_hold_s = 0.0


func evaluate_red_drop_credit(pos_in: Vector2, state: Dictionary) -> void:
	var box_num := int(state.get("red_tire_in_box", pit_box_at_point(pos_in)))
	var true_assigned := _true_assigned_box()
	if box_num == true_assigned:
		red_drop_location = "assigned_box"
	elif box_num > 0:
		red_drop_location = "other_box"
	else:
		red_drop_location = "other_area"


func pit_box_at_point(pos_in: Vector2) -> int:
	if world == null:
		return 0
	for b in world.pit_boxes_in:
		if pos_in.x >= float(b["x0"]) and pos_in.x <= float(b["x1"]) and pos_in.y >= float(b["y0"]) and pos_in.y <= float(b["y1"]):
			return int(b["box"])
	return 0
