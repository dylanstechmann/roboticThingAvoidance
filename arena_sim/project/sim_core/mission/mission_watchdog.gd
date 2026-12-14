class_name MissionWatchdog
extends RefCounted

const STALL_WINDOW_S := 1.5
const STALL_MIN_PROGRESS_IN := 1.25
const SPIN_STALL_MIN_PROGRESS_IN := 2.5
const STALL_MIN_TURN_RAD := 0.35
const RECOVERY_REVERSE_S := 0.7
const RECOVERY_REAIM_MAX_S := 1.0
const STALL_SPOT_RADIUS_IN := 6.0
const REGION_STALL_RADIUS_IN := 18.0
const REGION_STALL_WINDOW_S := 25.0
const MAX_RECOVERIES_PER_SPOT := 6
const TIPPED_TILT_DEG := 45.0
const TIPPED_HOLD_S := 0.25

var stall_anchor_pos: Vector2 = Vector2.ZERO
var stall_anchor_heading: float = 0.0
var stall_anchor_t: float = 0.0
var trans_stall_anchor_pos: Vector2 = Vector2.ZERO
var trans_stall_t: float = 0.0
var recovery_phase: String = ""
var recovery_t: float = 0.0
var recovery_v: float = -0.35
var recovery_w: float = 0.0
var last_rev_stuck: bool = false
var rev_stuck_streak: int = 0
var last_recovery_w_sign: float = 1.0
var stall_recoveries: int = 0
var stall_spot: Vector2 = Vector2.ZERO
var stall_spot_count: int = 0
var region_stall_pos: Vector2 = Vector2.ZERO
var region_stall_count: int = 0
var region_stall_t: float = -100.0
var tipped_t: float = 0.0
var oracle_reads_count: int = 0
var last_tilt_deg: float = 0.0
var last_encoder_delta: Vector2 = Vector2.ZERO
var _enforced_lanes_active: bool = false


func reset(start_pose: Vector3, t_s: float = 0.0) -> void:
	stall_anchor_pos = Vector2(start_pose.x, start_pose.y)
	stall_anchor_heading = start_pose.z
	stall_anchor_t = t_s
	trans_stall_anchor_pos = Vector2(start_pose.x, start_pose.y)
	trans_stall_t = t_s
	recovery_phase = ""
	recovery_t = 0.0
	recovery_v = -0.35
	recovery_w = 0.0
	last_rev_stuck = false
	rev_stuck_streak = 0
	last_recovery_w_sign = 1.0
	stall_recoveries = 0
	stall_spot = Vector2.ZERO
	stall_spot_count = 0
	region_stall_pos = Vector2.ZERO
	region_stall_count = 0
	region_stall_t = -100.0
	tipped_t = 0.0
	oracle_reads_count = 0
	last_tilt_deg = 0.0
	last_encoder_delta = Vector2.ZERO


func reset_anchors(pose_in: Vector3, t_s: float) -> void:
	recovery_phase = ""
	recovery_t = 0.0
	stall_anchor_pos = Vector2(pose_in.x, pose_in.y)
	stall_anchor_heading = pose_in.z
	stall_anchor_t = t_s
	trans_stall_anchor_pos = Vector2(pose_in.x, pose_in.y)
	trans_stall_t = t_s


func check_tipped(using_external_pose: bool, state: Dictionary, step_dt: float, phase: String) -> bool:
	if using_external_pose and state.has("tilt_deg") and step_dt > 0.0 and not (phase in ["WAIT_START", "SWITCH_HOLD", "DONE", "STOPPED"]):
		if float(state["tilt_deg"]) > TIPPED_TILT_DEG:
			tipped_t += step_dt
			if tipped_t >= TIPPED_HOLD_S:
				return true
		else:
			tipped_t = 0.0
	return false


func get_recovery_command(pose_in: Vector3, target_pt: Vector2, lift_target_m: float, gate_target_open: float) -> Dictionary:
	if recovery_phase == "reverse":
		var eff_w := recovery_w
		if _enforced_lanes_active and pose_in.x >= 41.0 and pose_in.x <= 83.0:
			var stripe_y_g := 11.98 if pose_in.y < 24.0 else 36.02
			var dy_g := pose_in.y - stripe_y_g
			var cos_g := cos(pose_in.z)
			if absf(dy_g) < 3.5 and absf(cos_g) > 0.25:
				var safe_w_g := -signf(cos_g) * (1.0 if dy_g >= 0.0 else -1.0)
				if eff_w * safe_w_g < 0.0:
					eff_w = 0.0
		return {
			"v_cmd": recovery_v,
			"w_cmd": eff_w,
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}
	if recovery_phase == "reaim":
		var alpha_rec := SensorSuite.wrap_angle(atan2(target_pt.y - pose_in.y, target_pt.x - pose_in.x) - pose_in.z)
		return {
			"v_cmd": 0.0,
			"w_cmd": 0.8 * signf(alpha_rec),
			"lift_target_m": lift_target_m,
			"gate_target_open": gate_target_open,
		}
	return {}


func update_stall_watchdog(ctx: Dictionary, cmd: Dictionary, dt: float) -> Dictionary:
	var oracle_free := bool(ctx.get("oracle_free", false))
	var pose_in: Vector3 = (ctx.get("odometry_pose_in", ctx.get("sensed_pose_in", Vector3.ZERO)) as Vector3) if oracle_free else (ctx.get("odometry_pose_in", ctx.get("pose_in", Vector3.ZERO)) as Vector3)
	var pos := Vector2(pose_in.x, pose_in.y)
	var t_s := float(ctx.get("t_s", 0.0))
	var phase := str(ctx.get("phase", ""))
	var has_live_obs := bool(ctx.get("has_live_obs", false))
	var raw_obs: Variant = ctx.get("active_obstacles", [])
	var active_obs: Array = (raw_obs as Array) if (raw_obs is Array) else []
	if not oracle_free:
		if active_obs.is_empty() and ctx.has("plush_obstacles_live") and (ctx["plush_obstacles_live"] is Array):
			oracle_reads_count += 1
			active_obs = ctx["plush_obstacles_live"] as Array
		elif bool(ctx.get("active_obstacles_is_oracle", false)):
			oracle_reads_count += 1
	var has_enc := ctx.has("encoder_delta") and (ctx["encoder_delta"] is Vector2)
	last_encoder_delta = (ctx["encoder_delta"] as Vector2) if has_enc else Vector2.ZERO
	last_tilt_deg = float(ctx.get("tilt_deg", 0.0))
	var tipped_warning := absf(last_tilt_deg) > TIPPED_TILT_DEG
	var target_pt: Vector2 = ctx.get("target_pt", pos) as Vector2
	var pit_align_entry := bool(ctx.get("pit_align_entry", false))
	var enforced_lanes := bool(ctx.get("enforced_lanes", false))
	_enforced_lanes_active = enforced_lanes
	var has_pit_corner := ctx.has("pit_corner_pt")
	var pit_corner_pt: Vector2 = ctx.get("pit_corner_pt", Vector2.ZERO) as Vector2

	if not recovery_phase.is_empty():
		recovery_t += dt
		if recovery_phase == "reverse":
			var near_enforced_stripe := false
			if enforced_lanes and recovery_t >= 0.15:
				var stripe_y := 11.98 if pos.y < 24.0 else 36.02
				var dy_stripe := pos.y - stripe_y
				var rev_dir_y := -sin(pose_in.z)
				var moving_to_stripe := (rev_dir_y * dy_stripe < 0.0)
				if pos.x >= 41.5 and pos.x <= 82.5 and absf(dy_stripe) < 1.85 and moving_to_stripe:
					near_enforced_stripe = true
				elif stall_anchor_pos.x > 80.2 and pos.x <= 81.6 and (absf(dy_stripe) < 2.2 or (absf(dy_stripe) < 4.0 and moving_to_stripe)):
					near_enforced_stripe = true
				elif stall_anchor_pos.x < 43.8 and pos.x >= 42.4 and (absf(dy_stripe) < 2.2 or (absf(dy_stripe) < 4.0 and moving_to_stripe)):
					near_enforced_stripe = true
			var use_region_rev := (not enforced_lanes) and (phase == "LAP")
			var eff_spot_rev := maxi(stall_spot_count, region_stall_count) if use_region_rev else stall_spot_count
			var eff_rev_s := RECOVERY_REVERSE_S + (0.35 * float(mini(eff_spot_rev - 1, 2)) if eff_spot_rev >= 2 else 0.0)
			if (phase == "PARK") and stall_anchor_pos.x >= 10.2 and stall_anchor_pos.x < 15.0 and eff_spot_rev >= 1:
				eff_rev_s = maxf(eff_rev_s, 1.15)
			if near_enforced_stripe or recovery_t >= eff_rev_s:
				if (not near_enforced_stripe) and has_live_obs and pos.distance_to(stall_anchor_pos) < 0.35:
					last_rev_stuck = true
					rev_stuck_streak += 1
					stall_spot_count += 1
					if stall_spot_count > MAX_RECOVERIES_PER_SPOT:
						return {
							"override_cmd": {"v_cmd": 0.0, "w_cmd": 0.0},
							"recovery_active": false,
							"spot_count": stall_spot_count,
							"stall_recoveries": stall_recoveries,
							"stop_reason": "stuck",
							"triggered_stall": false,
							"nearest_obs": {},
							"nearest_dist": INF,
							"new_pit_stage": "",
							"event_key": "",
							"event_t": t_s,
							"oracle_reads_count": oracle_reads_count,
							"tilt_deg": last_tilt_deg,
							"tipped_warning": tipped_warning,
							"encoder_delta": last_encoder_delta,
						}
				else:
					last_rev_stuck = false
					rev_stuck_streak = 0
				recovery_phase = "reaim"
				recovery_t = 0.0
		elif recovery_phase == "reaim":
			var alpha := SensorSuite.wrap_angle(atan2(target_pt.y - pose_in.y, target_pt.x - pose_in.x) - pose_in.z)
			var eff_reaim_s := RECOVERY_REAIM_MAX_S + (0.25 if stall_spot_count >= 2 else 0.0)
			if absf(alpha) < 0.25 or recovery_t >= eff_reaim_s:
				recovery_phase = ""
				recovery_t = 0.0
				stall_anchor_pos = pos
				stall_anchor_heading = pose_in.z
				stall_anchor_t = t_s
				trans_stall_anchor_pos = pos
				trans_stall_t = t_s
		var rec_cmd_active: Variant = null
		if not recovery_phase.is_empty():
			rec_cmd_active = get_recovery_command(pose_in, target_pt, 0.0, 0.0)
		return {
			"override_cmd": rec_cmd_active,
			"recovery_active": not recovery_phase.is_empty(),
			"spot_count": stall_spot_count,
			"stall_recoveries": stall_recoveries,
			"stop_reason": "",
			"triggered_stall": false,
			"nearest_obs": {},
			"nearest_dist": INF,
			"new_pit_stage": "",
			"event_key": "",
			"event_t": t_s,
			"oracle_reads_count": oracle_reads_count,
			"tilt_deg": last_tilt_deg,
			"tipped_warning": tipped_warning,
			"encoder_delta": last_encoder_delta,
		}

	if stall_spot_count > 0 and pos.distance_to(stall_spot) > STALL_SPOT_RADIUS_IN * 2.5:
		stall_spot_count = 0
		last_rev_stuck = false
		rev_stuck_streak = 0
	if region_stall_count > 0 and (pos.distance_to(region_stall_pos) > REGION_STALL_RADIUS_IN + 6.0 or (t_s - region_stall_t) > REGION_STALL_WINDOW_S):
		region_stall_count = 0

	var commanding_motion := absf(float(cmd.get("v_cmd", 0.0))) >= 0.08 or absf(float(cmd.get("w_cmd", 0.0))) >= 0.3
	if not commanding_motion or pos.distance_to(trans_stall_anchor_pos) >= SPIN_STALL_MIN_PROGRESS_IN:
		trans_stall_anchor_pos = pos
		trans_stall_t = t_s
	var spin_stalled := has_live_obs and commanding_motion and (t_s - trans_stall_t) >= 4.5
	if (
		not spin_stalled
		and (
			not commanding_motion
			or pos.distance_to(stall_anchor_pos) >= STALL_MIN_PROGRESS_IN
			or absf(SensorSuite.wrap_angle(pose_in.z - stall_anchor_heading)) >= STALL_MIN_TURN_RAD
		)
	):
		stall_anchor_pos = pos
		stall_anchor_heading = pose_in.z
		stall_anchor_t = t_s
		return {
			"override_cmd": null,
			"recovery_active": false,
			"spot_count": stall_spot_count,
			"stall_recoveries": stall_recoveries,
			"stop_reason": "",
			"triggered_stall": false,
			"nearest_obs": {},
			"nearest_dist": INF,
			"new_pit_stage": "",
			"event_key": "",
			"event_t": t_s,
			"oracle_reads_count": oracle_reads_count,
			"tilt_deg": last_tilt_deg,
			"tipped_warning": tipped_warning,
			"encoder_delta": last_encoder_delta,
		}

	if (t_s - stall_anchor_t) >= STALL_WINDOW_S or spin_stalled:
		trans_stall_anchor_pos = pos
		trans_stall_t = t_s
		stall_recoveries += 1
		var event_key := "stall_recovery_%d" % stall_recoveries
		if stall_spot_count > 0 and pos.distance_to(stall_spot) <= STALL_SPOT_RADIUS_IN:
			stall_spot_count += 1
		else:
			stall_spot = pos
			stall_spot_count = 1

		if region_stall_count > 0 and pos.distance_to(region_stall_pos) <= REGION_STALL_RADIUS_IN and (t_s - region_stall_t) <= REGION_STALL_WINDOW_S:
			region_stall_count += 1
		else:
			region_stall_pos = pos
			region_stall_count = 1
		region_stall_t = t_s
		var use_region_level := (not enforced_lanes) and (phase == "LAP")
		var eff_spot_level := maxi(stall_spot_count, region_stall_count) if use_region_level else stall_spot_count

		if stall_spot_count > MAX_RECOVERIES_PER_SPOT:
			return {
				"override_cmd": {"v_cmd": 0.0, "w_cmd": 0.0},
				"recovery_active": false,
				"spot_count": stall_spot_count,
				"stall_recoveries": stall_recoveries,
				"stop_reason": "stuck",
				"triggered_stall": false,
				"nearest_obs": {},
				"nearest_dist": INF,
				"new_pit_stage": "",
				"event_key": event_key,
				"event_t": t_s,
				"oracle_reads_count": oracle_reads_count,
				"tilt_deg": last_tilt_deg,
				"tipped_warning": tipped_warning,
				"encoder_delta": last_encoder_delta,
			}

		var nearest_obs: Dictionary = {}
		var nearest_dist := 14.0
		for obs_v in active_obs:
			if not (obs_v is Dictionary):
				continue
			var obs_d: Dictionary = obs_v
			var oc := Vector2(float(obs_d.get("cx_in", 0.0)), float(obs_d.get("cy_in", 0.0)))
			var od := pos.distance_to(oc)
			if od <= nearest_dist:
				nearest_dist = od
				nearest_obs = obs_d

		var new_pit_stage := ""
		if pit_align_entry and (phase in ["TO_PIT", "PARK"]) and has_pit_corner:
			if stall_spot_count >= 2 and phase == "TO_PIT" and not nearest_obs.is_empty() and pos.x < 26.0:
				new_pit_stage = "approach"
			else:
				new_pit_stage = "to_corner" if pos.distance_to(pit_corner_pt) < 10.0 else "approach"

		var hv := Vector2(cos(pose_in.z), sin(pose_in.z))
		if last_rev_stuck:
			recovery_v = -0.55
			if rev_stuck_streak % 2 == 1:
				recovery_w = 0.0
			else:
				recovery_w = -0.65 * last_recovery_w_sign
				last_recovery_w_sign = -last_recovery_w_sign
		else:
			recovery_v = -0.50 if eff_spot_level >= 2 else -0.35
			if eff_spot_level >= 2:
				recovery_w = -0.65 * last_recovery_w_sign
				if (not enforced_lanes) and phase == "LAP" and pos.x >= 40.0 and pos.x <= 84.0:
					if pos.y < 8.8 and sin(pose_in.z) < -0.20:
						# Wedged nose-south against outer south wall: back out & swing nose into open inner corridor
						recovery_w = 0.65 if (eff_spot_level % 2 == 0) else -0.55
					elif pos.y > 39.2 and sin(pose_in.z) > 0.20:
						# Wedged nose-north against outer north wall: back out & swing nose into open inner corridor
						recovery_w = -0.65 if (eff_spot_level % 2 == 0) else 0.55
			elif not nearest_obs.is_empty():
				var obs_c := Vector2(float(nearest_obs.get("cx_in", 0.0)), float(nearest_obs.get("cy_in", 0.0)))
				var cross := hv.cross(obs_c - pos)
				recovery_w = -0.5 * signf(cross) if absf(cross) > 1e-9 else 0.5
			else:
				recovery_w = 0.5 if (eff_spot_level % 2 == 1) else -0.5
			if absf(recovery_w) > 1e-6:
				last_recovery_w_sign = signf(recovery_w)
		if enforced_lanes and pos.x >= 42.5 and pos.x <= 81.5:
			var stripe_y_s := 11.98 if pos.y < 24.0 else 36.02
			var dy_s := pos.y - stripe_y_s
			if absf(dy_s) < 5.5 and absf(hv.x) > 0.25:
				# Steer reversing tail strictly AWAY from straightaway white stripe (y=11.98 / 36.02)
				var safe_w_sign := -signf(hv.x) * (1.0 if dy_s >= 0.0 else -1.0)
				recovery_w = absf(recovery_w if absf(recovery_w) > 0.2 else 0.45) * safe_w_sign
				last_recovery_w_sign = safe_w_sign
			elif absf(dy_s) < 2.5:
				# Facing nearly perpendicular to stripe: straight backup or abort reverse quickly if tail points at stripe
				recovery_w = 0.0
		if (phase in ["TO_PIT", "PARK"]) and pos.x < 14.5 and cos(pose_in.z) < -0.4:
			# Back straight out of the narrow 12 in pit box instead of swinging corners into rails/red tire
			recovery_v = -0.42
			recovery_w = clampf(1.2 * SensorSuite.wrap_angle(PI - pose_in.z), -0.30, 0.30)

		recovery_phase = "reverse"
		recovery_t = 0.0

		return {
			"override_cmd": {"v_cmd": recovery_v, "w_cmd": recovery_w},
			"recovery_active": true,
			"spot_count": stall_spot_count,
			"stall_recoveries": stall_recoveries,
			"stop_reason": "",
			"triggered_stall": true,
			"nearest_obs": nearest_obs,
			"nearest_dist": nearest_dist,
			"new_pit_stage": new_pit_stage,
			"event_key": event_key,
			"event_t": t_s,
			"oracle_reads_count": oracle_reads_count,
			"tilt_deg": last_tilt_deg,
			"tipped_warning": tipped_warning,
			"encoder_delta": last_encoder_delta,
		}

	return {
		"override_cmd": null,
		"recovery_active": false,
		"spot_count": stall_spot_count,
		"stall_recoveries": stall_recoveries,
		"stop_reason": "",
		"triggered_stall": false,
		"nearest_obs": {},
		"nearest_dist": INF,
		"new_pit_stage": "",
		"event_key": "",
		"event_t": t_s,
		"oracle_reads_count": oracle_reads_count,
		"tilt_deg": last_tilt_deg,
		"tipped_warning": tipped_warning,
		"encoder_delta": last_encoder_delta,
	}
