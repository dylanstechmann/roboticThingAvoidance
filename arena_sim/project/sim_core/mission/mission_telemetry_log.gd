class_name MissionTelemetryLog
extends RefCounted

const BONUS_S := 165.0
const AUTO_STOP_S := 178.0
const HARD_CAP_S := 180.0
const EXCHANGE_S := 8.0
const MISSION_LOG_DT_S := 0.05
const MISSION_LOG_MAX_RECORDS := 3600

var mlog_header: Dictionary = {}
var mlog_records: Array[Dictionary] = []
var mlog_dt_accum: float = 0.0
var mlog_enc_frac: Vector2 = Vector2.ZERO
var mlog_enc_accum: Vector2i = Vector2i.ZERO
var mlog_gyro_sum: float = 0.0
var mlog_gyro_cnt: int = 0
var mlog_prev_white: Array[bool] = []
var mlog_has_prev_white: bool = false
var mlog_last_wall_tof: Array = [null, null, null, null]
var mlog_pending_obs: Dictionary = {}

var cur_wall_clearance_in: float = -1.0
var cur_veh_clearance_in: float = -1.0
var min_wall_clearance_in: float = INF
var min_veh_clearance_in: float = INF
var min_wall_phase: String = ""
var min_veh_phase: String = ""
var nearest_wall_robot_pt: Vector2 = Vector2.ZERO
var nearest_wall_obs_pt: Vector2 = Vector2.ZERO
var nearest_wall_valid: bool = false
var nearest_veh_robot_pt: Vector2 = Vector2.ZERO
var nearest_veh_obs_pt: Vector2 = Vector2.ZERO
var nearest_veh_valid: bool = false


func reset(start_pose: Vector3, preset_id: String, lap_length_in: float) -> void:
	mlog_records.clear()
	mlog_dt_accum = 0.0
	mlog_enc_frac = Vector2.ZERO
	mlog_enc_accum = Vector2i.ZERO
	mlog_gyro_sum = 0.0
	mlog_gyro_cnt = 0
	mlog_prev_white = []
	mlog_has_prev_white = false
	mlog_last_wall_tof = [null, null, null, null]
	mlog_pending_obs.clear()

	cur_wall_clearance_in = -1.0
	cur_veh_clearance_in = -1.0
	min_wall_clearance_in = INF
	min_veh_clearance_in = INF
	min_wall_phase = ""
	min_veh_phase = ""
	nearest_wall_robot_pt = Vector2.ZERO
	nearest_wall_obs_pt = Vector2.ZERO
	nearest_wall_valid = false
	nearest_veh_robot_pt = Vector2.ZERO
	nearest_veh_obs_pt = Vector2.ZERO
	nearest_veh_valid = false

	mlog_header = {
		"v": 1,
		"log": "mission",
		"start_pose": [snappedf(start_pose.x, 0.0001), snappedf(start_pose.y, 0.0001), snappedf(start_pose.z, 0.00001)],
		"dt_s": MISSION_LOG_DT_S,
		"preset": preset_id,
		"lap_length_m": snappedf(maxf(0.1, lap_length_in * RobotConfig.IN_TO_M), 0.0001),
		"stop_at_s": AUTO_STOP_S,
		"sensing": "full",
	}


func accumulate_ekf_imu(enc_delta: Vector2, gyro_val: float) -> void:
	mlog_enc_frac += enc_delta
	var dl_i := int(floor(mlog_enc_frac.x))
	var dr_i := int(floor(mlog_enc_frac.y))
	mlog_enc_frac -= Vector2(float(dl_i), float(dr_i))
	mlog_enc_accum += Vector2i(dl_i, dr_i)
	mlog_gyro_sum += gyro_val
	mlog_gyro_cnt += 1


func record_tick(rec: Dictionary) -> void:
	if mlog_records.size() >= MISSION_LOG_MAX_RECORDS:
		return
	mlog_records.append(rec)


func record_mission_log_tick(
	step_dt: float,
	prev_phase: String,
	prev_laps: int,
	cur_phase: String,
	cur_laps: int,
	exchange_result: String,
	t_s: float,
	odometry_m: float,
	last_white_bits: Array[bool],
	sim_w_rad_s: float,
	ekf_pose: Vector3,
	band_rings: Dictionary,
	cur_pose: Vector3,
	cam_read: Dictionary,
	state: Dictionary,
	chassis_length_in: float = 10.0,
	chassis_width_in: float = 10.0,
	chassis_shape: String = "square"
) -> void:
	if step_dt <= 0.0 or mlog_records.size() >= MISSION_LOG_MAX_RECORDS:
		return
	if prev_phase == "ENTER" and cur_phase == "LAP":
		mlog_pending_obs["checker_crossing"] = true
	elif prev_phase == "EXIT_PIT" and cur_phase == "LAP":
		mlog_pending_obs["checker_crossing"] = true
	elif cur_laps > prev_laps:
		mlog_pending_obs["checker_crossing"] = true
	if prev_phase == "TO_PIT" and cur_phase == "EXCHANGE":
		mlog_pending_obs["at_pit_box"] = true
	if prev_phase == "EXCHANGE" and cur_phase == "EXIT_PIT":
		if exchange_result == "done":
			mlog_pending_obs["exchange_done"] = true
		else:
			mlog_pending_obs["exchange_failed"] = true
	if prev_phase == "PARK" and cur_phase == "DONE":
		mlog_pending_obs["in_assigned_box"] = true
	if bool(state.get("estop", false)):
		mlog_pending_obs["estop"] = true

	mlog_dt_accum += step_dt
	var phase_changed := (cur_phase != prev_phase)
	if mlog_dt_accum < MISSION_LOG_DT_S - 1e-5 and not phase_changed and not mlog_records.is_empty():
		return

	var white_bits: Array = []
	if last_white_bits.size() == 8:
		for wb in last_white_bits:
			white_bits.append(bool(wb))
	else:
		var outer: PackedVector2Array = band_rings.get("outer", PackedVector2Array())
		var inner: PackedVector2Array = band_rings.get("inner", PackedVector2Array())
		if not outer.is_empty() and not inner.is_empty():
			for wb in SensorSuite.reflectance_read(cur_pose, outer, inner, chassis_length_in, chassis_width_in, chassis_shape):
				white_bits.append(bool(wb))
		else:
			for _k in range(8):
				white_bits.append(false)

	var changes: Array = []
	if mlog_has_prev_white and mlog_prev_white.size() == white_bits.size():
		for k in range(white_bits.size()):
			if bool(white_bits[k]) != mlog_prev_white[k]:
				changes.append(k)
	mlog_prev_white.clear()
	for wb in white_bits:
		mlog_prev_white.append(bool(wb))
	mlog_has_prev_white = true

	var gyro_avg := (mlog_gyro_sum / float(mlog_gyro_cnt)) if mlog_gyro_cnt > 0 else sim_w_rad_s
	var obs_out := mlog_pending_obs.duplicate(true)
	obs_out["odometry_m"] = snappedf(odometry_m, 0.0001)
	if cam_read.has("flag_up"):
		obs_out["flag_up"] = bool(cam_read["flag_up"])
	if bool(cam_read.get("tag_visible", false)):
		obs_out["tag_id"] = int(cam_read.get("tag_id", 0))

	var tof_out: Array = []
	for ti in range(4):
		tof_out.append(mlog_last_wall_tof[ti] if ti < mlog_last_wall_tof.size() else null)

	record_tick({
		"v": 1,
		"seq": mlog_records.size(),
		"t_s": snappedf(t_s, 0.0001),
		"enc": [mlog_enc_accum.x, mlog_enc_accum.y],
		"gyro": snappedf(gyro_avg, 0.0001),
		"white": white_bits,
		"changes": changes,
		"tof": tof_out,
		"obs": obs_out,
		"state": cur_phase,
		"pose": [snappedf(ekf_pose.x, 0.0001), snappedf(ekf_pose.y, 0.0001), snappedf(ekf_pose.z, 0.00001)],
	})
	mlog_dt_accum = 0.0
	mlog_enc_accum = Vector2i.ZERO
	mlog_gyro_sum = 0.0
	mlog_gyro_cnt = 0
	mlog_pending_obs.clear()


func get_mission_log_count() -> int:
	return mlog_records.size()


func export_jsonl(
	fallback_pose: Vector3 = Vector3.ZERO,
	preset_id: String = "aggressive",
	lap_length_in: float = 160.0
) -> String:
	var hdr := mlog_header.duplicate(true)
	if hdr.is_empty():
		hdr = {
			"v": 1,
			"log": "mission",
			"start_pose": [snappedf(fallback_pose.x, 0.0001), snappedf(fallback_pose.y, 0.0001), snappedf(fallback_pose.z, 0.00001)],
			"dt_s": MISSION_LOG_DT_S,
			"preset": preset_id,
			"lap_length_m": snappedf(maxf(0.1, lap_length_in * RobotConfig.IN_TO_M), 0.0001),
			"stop_at_s": AUTO_STOP_S,
			"sensing": "full",
		}
	var lines: PackedStringArray = PackedStringArray()
	lines.append(JSON.stringify(hdr))
	for rec in mlog_records:
		lines.append(JSON.stringify(rec))
	return "\n".join(lines) + "\n"


func compute_score(params: Dictionary) -> Dictionary:
	return evaluate_gm2_v3_score(params)


static func evaluate_gm2_v3_score(params: Dictionary) -> Dictionary:
	var green_start := bool(params.get("green_start", false))
	var early_start := bool(params.get("early_start", false))
	var entered := bool(params.get("entered", false))
	var laps := clampi(int(params.get("laps", 0)), 0, 3)
	var finish_s := float(params.get("finish_s", -1.0))
	var parked := bool(params.get("parked", false))
	var is_physical := bool(params.get("physical_exchange", true))
	var red_loc := str(params.get("red_drop_location", "none"))
	var blue_loc := str(params.get("blue_source_location", "none"))
	var blue_revoked := bool(params.get("blue_revoked", false))
	var exch_res := str(params.get("exchange_result", ""))
	var wall_arr: Array = params.get("wall_contacts", [0, 0, 0])
	var pit_wall_arr: Array = params.get("pit_wall_contacts", [0, 0, 0])
	var veh_arr: Array = params.get("vehicle_contacts", [0, 0, 0])
	var flag_up := bool(params.get("flag_servo_up", false))
	var line_viol := int(params.get("line_violations", 0))
	var h_abort := bool(params.get("human_abort", false))

	var green_pts := 0
	if early_start:
		green_pts = -2
	elif green_start:
		green_pts = 10

	var entry_pts := 25 if entered else 0
	var finished_in_time := (laps >= 3) and (finish_s >= 0.0) and (finish_s <= HARD_CAP_S)
	var finish_pts := 100 if finished_in_time else 0
	var speed_bonus_pts := 30 if (finished_in_time and finish_s < BONUS_S) else 0
	var parking_pts := 15 if parked else 0

	var red_drop_pts := 0
	var blue_pickup_pts := 0
	var timed_exchange_pts := 0

	if is_physical:
		if red_loc == "assigned_box":
			red_drop_pts = 25
		elif red_loc == "other_box" or red_loc == "other_area":
			red_drop_pts = 12

		if not blue_revoked:
			if blue_loc == "assigned_box":
				blue_pickup_pts = 40
			elif blue_loc == "other_box" or blue_loc == "other_area":
				blue_pickup_pts = 20
	else:
		if exch_res == "done":
			timed_exchange_pts = 65

	var wall_clean_pts := 0
	var vehicle_clean_pts := 0
	for i in range(laps):
		var wc := int(wall_arr[i]) if i < wall_arr.size() else 0
		var vc := int(veh_arr[i]) if i < veh_arr.size() else 0
		if wc == 0:
			wall_clean_pts += 15
		if vc == 0:
			vehicle_clean_pts += 25

	var flag_pts := 25 if (flag_up and laps >= 3) else 0
	var total := (
		green_pts
		+ entry_pts
		+ finish_pts
		+ speed_bonus_pts
		+ parking_pts
		+ red_drop_pts
		+ blue_pickup_pts
		+ timed_exchange_pts
		+ wall_clean_pts
		+ vehicle_clean_pts
		+ flag_pts
	)

	var wc_copy: Array[int] = [
		int(wall_arr[0]) if wall_arr.size() > 0 else 0,
		int(wall_arr[1]) if wall_arr.size() > 1 else 0,
		int(wall_arr[2]) if wall_arr.size() > 2 else 0,
	]
	var pwc_copy: Array[int] = [
		int(pit_wall_arr[0]) if pit_wall_arr.size() > 0 else 0,
		int(pit_wall_arr[1]) if pit_wall_arr.size() > 1 else 0,
		int(pit_wall_arr[2]) if pit_wall_arr.size() > 2 else 0,
	]
	var vc_copy: Array[int] = [
		int(veh_arr[0]) if veh_arr.size() > 0 else 0,
		int(veh_arr[1]) if veh_arr.size() > 1 else 0,
		int(veh_arr[2]) if veh_arr.size() > 2 else 0,
	]
	var pts_lost_wall := maxi(0, laps * 15 - wall_clean_pts)
	var pts_lost_veh := maxi(0, laps * 25 - vehicle_clean_pts)
	var g05_yellow := early_start or bool(params.get("g05_foul", false))
	var c03_yellow := int(params.get("c03_yellow_cards", 1 if (line_viol >= 2 or bool(params.get("illegal_contact", false)) or bool(params.get("c03_foul", false))) else 0))
	var yellow_cards := int(params.get("yellow_cards", (1 if g05_yellow else 0) + c03_yellow))
	var explicit_red := bool(params.get("red_card", false)) or int(params.get("red_cards", 0)) > 0
	var c03_red := h_abort or bool(params.get("c03_red_card", false)) or (yellow_cards >= 2)
	var red_cards := int(params.get("red_cards", 1 if (explicit_red or c03_red) else 0))
	var card_codes: Array[String] = []
	if g05_yellow:
		card_codes.append("G05_YELLOW")
	if c03_yellow > 0:
		card_codes.append("C03_YELLOW")
	if red_cards > 0:
		card_codes.append("C03_RED")
	if explicit_red or (bool(params.get("enforce_red_card_zero", false)) and red_cards > 0):
		total = 0

	return {
		"rule_set": "GM2-V3.1-2026-10-04",
		"max_pts": 390,
		"bonus_s": BONUS_S,
		"auto_stop_s": AUTO_STOP_S,
		"hard_cap_s": HARD_CAP_S,
		"exchange_s": EXCHANGE_S,
		"physical_exchange": is_physical,
		"green_start_pts": green_pts,
		"course_entry_pts": entry_pts,
		"finish_3_laps_pts": finish_pts,
		"speed_bonus_pts": speed_bonus_pts,
		"final_parking_pts": parking_pts,
		"park_overlap_frac": clampf(float(params.get("park_overlap_frac", 0.0)), 0.0, 1.0),
		"red_drop_pts": red_drop_pts,
		"blue_pickup_pts": blue_pickup_pts,
		"timed_exchange_pts": timed_exchange_pts,
		"wall_clean_pts": wall_clean_pts,
		"vehicle_clean_pts": vehicle_clean_pts,
		"final_lap_flag_pts": flag_pts,
		"wall_contacts": wc_copy,
		"pit_wall_contacts": pwc_copy,
		"vehicle_contacts": vc_copy,
		"points_lost_wall": pts_lost_wall,
		"points_lost_vehicle": pts_lost_veh,
		"points_lost_total": maxi(0, 390 - total),
		"line_violations": line_viol,
		"blue_revoked": blue_revoked,
		"human_abort": h_abort,
		"yellow_cards": yellow_cards,
		"red_cards": red_cards,
		"g05_yellow_card": g05_yellow,
		"c03_yellow_cards": c03_yellow,
		"card_codes": card_codes,
		"total_pts": total,
	}


func compute_qual_card_summary(match_results: Array) -> Dictionary:
	return build_qual_card_summary(match_results)


static func build_qual_card_summary(match_results: Array) -> Dictionary:
	var valid_matches: Array[Dictionary] = []
	for m in match_results:
		if m is Dictionary:
			valid_matches.append(m as Dictionary)

	var total_yellow := 0
	var total_red := 0
	var g05_yellow_total := 0
	var c03_yellow_total := 0
	var c03_red_total := 0
	var card_events: Array[Dictionary] = []
	var qual_sets: Array[Dictionary] = []

	var set_idx := 0
	var pos := 0
	while pos < valid_matches.size():
		var set_end := mini(pos + 3, valid_matches.size())
		var set_scores: Array[int] = []
		var set_yellow := 0
		var set_red := 0
		for mi in range(pos, set_end):
			var md: Dictionary = valid_matches[mi]
			var raw_pts := int(md.get("total_pts", md.get("score", 0)))
			var m_g05 := bool(md.get("g05_yellow_card", md.get("early_start", false))) or bool(md.get("g05_foul", false))
			var line_v := int(md.get("line_violations", 0))
			var m_c03_y := int(md.get("c03_yellow_cards", 1 if (line_v >= 2 or bool(md.get("illegal_contact", false)) or bool(md.get("c03_foul", false))) else 0))
			var explicit_y := md.has("yellow_cards")
			var m_yellow := int(md["yellow_cards"]) if explicit_y else ((1 if m_g05 else 0) + m_c03_y)
			var explicit_r := md.has("red_cards") or md.has("red_card")
			var m_red := int(md.get("red_cards", 1 if bool(md.get("red_card", false)) else 0))
			if not explicit_r and (bool(md.get("human_abort", false)) or bool(md.get("c03_red_card", false))):
				m_red = maxi(m_red, 1)

			if m_g05:
				g05_yellow_total += 1
				card_events.append({"match_index": mi, "set_index": set_idx, "rule": "G05", "card": "yellow", "reason": "early_start"})
			if m_c03_y > 0:
				c03_yellow_total += m_c03_y
				card_events.append({"match_index": mi, "set_index": set_idx, "rule": "C03", "card": "yellow", "reason": "boundary_or_contact_foul"})
			if explicit_y and not m_g05 and m_c03_y == 0 and m_yellow > 0:
				c03_yellow_total += m_yellow
				card_events.append({"match_index": mi, "set_index": set_idx, "rule": "C03", "card": "yellow", "reason": "explicit_yellow_card"})

			set_yellow += m_yellow
			total_yellow += m_yellow

			var escalated_red := false
			if m_red == 0 and m_yellow > 0 and set_yellow >= 2:
				# GM1 C03: second Yellow Card escalates to a Red Card
				m_red = 1
				escalated_red = true
			if m_red > 0:
				set_red += m_red
				total_red += m_red
				c03_red_total += m_red
				card_events.append({
					"match_index": mi,
					"set_index": set_idx,
					"rule": "C03",
					"card": "red",
					"reason": "second_yellow_escalation" if escalated_red else "red_card_foul",
				})

			var eff_pts := 0 if m_red > 0 else raw_pts
			set_scores.append(eff_pts)

		var sorted_scores := set_scores.duplicate()
		sorted_scores.sort()
		sorted_scores.reverse()
		var b1 := int(sorted_scores[0]) if sorted_scores.size() >= 1 else 0
		var b2 := int(sorted_scores[1]) if sorted_scores.size() >= 2 else 0
		var b3 := int(sorted_scores[2]) if sorted_scores.size() >= 3 else 0
		qual_sets.append({
			"set_index": set_idx,
			"match_count": set_scores.size(),
			"match_scores": set_scores,
			"best_score": b1,
			"second_score": b2,
			"third_score": b3,
			"tiebreak_tuple": [b1, b2, b3],
			"yellow_cards": set_yellow,
			"red_cards": set_red,
		})
		set_idx += 1
		pos = set_end

	if qual_sets.is_empty():
		return {
			"rule_ref": "GM1-V3-4.7.1",
			"match_count": 0,
			"set_count": 0,
			"best_score": 0,
			"second_score": 0,
			"third_score": 0,
			"tiebreak_tuple": [0, 0, 0],
			"yellow_cards": 0,
			"red_cards": 0,
			"g05_yellow_cards": 0,
			"c03_yellow_cards": 0,
			"c03_red_cards": 0,
			"card_events": card_events,
			"qualification_sets": qual_sets,
		}

	var ranked_sets := rank_qual_cards(qual_sets)
	var top_set: Dictionary = ranked_sets[0] as Dictionary
	return {
		"rule_ref": "GM1-V3-4.7.1",
		"match_count": valid_matches.size(),
		"set_count": qual_sets.size(),
		"best_score": int(top_set.get("best_score", 0)),
		"second_score": int(top_set.get("second_score", 0)),
		"third_score": int(top_set.get("third_score", 0)),
		"tiebreak_tuple": top_set.get("tiebreak_tuple", [0, 0, 0]),
		"yellow_cards": total_yellow,
		"red_cards": total_red,
		"g05_yellow_cards": g05_yellow_total,
		"c03_yellow_cards": c03_yellow_total,
		"c03_red_cards": c03_red_total,
		"card_events": card_events,
		"qualification_sets": qual_sets,
	}


static func compare_qual_cards(a: Dictionary, b: Dictionary) -> bool:
	var a1 := int(a.get("best_score", 0))
	var b1 := int(b.get("best_score", 0))
	if a1 != b1:
		return a1 > b1
	var a2 := int(a.get("second_score", 0))
	var b2 := int(b.get("second_score", 0))
	if a2 != b2:
		return a2 > b2
	var a3 := int(a.get("third_score", 0))
	var b3 := int(b.get("third_score", 0))
	if a3 != b3:
		return a3 > b3
	var ar := int(a.get("red_cards", 0))
	var br := int(b.get("red_cards", 0))
	if ar != br:
		return ar < br
	return int(a.get("yellow_cards", 0)) < int(b.get("yellow_cards", 0))


static func rank_qual_cards(cards: Array) -> Array:
	var out: Array = []
	for c in cards:
		if c is Dictionary:
			out.append((c as Dictionary).duplicate(true))
	out.sort_custom(func(a: Dictionary, b: Dictionary) -> bool:
		return compare_qual_cards(a, b)
	)
	return out


static func build_zero_oracle_audit(
	controller_mode: String,
	planner: Variant = null,
	exchange_sm: Variant = null,
	watchdog: Variant = null,
	sensor_pipeline: String = "ekf_tof_vmap_cam",
	sensed_rl_enabled: bool = false,
	route_planner_oracle_reads: int = 0
) -> Dictionary:
	var p_reads := (int(planner.oracle_reads_count) if (planner != null and planner is Object and "oracle_reads_count" in planner) else 0) + maxi(0, route_planner_oracle_reads)
	var e_reads := int(exchange_sm.oracle_reads_count) if (exchange_sm != null and exchange_sm is Object and "oracle_reads_count" in exchange_sm) else 0
	var w_reads := int(watchdog.oracle_reads_count) if (watchdog != null and watchdog is Object and "oracle_reads_count" in watchdog) else 0
	var total_reads := p_reads + e_reads + w_reads
	var is_oracle_free := (controller_mode == "sensed_recovery") or sensed_rl_enabled
	return {
		"active": is_oracle_free,
		"oracle_free": is_oracle_free,
		"sensed_rl_enabled": sensed_rl_enabled,
		"controller_oracle_free": is_oracle_free and total_reads == 0,
		"sensor_pipeline": sensor_pipeline,
		"oracle_reads_count": total_reads,
		"planner_oracle_reads": p_reads,
		"route_planner_oracle_reads": p_reads,
		"exchange_oracle_reads": e_reads,
		"watchdog_oracle_reads": w_reads,
	}


func get_clearance_margins() -> Dictionary:
	return {
		"cur_wall_in": snappedf(cur_wall_clearance_in, 0.01) if nearest_wall_valid else -1.0,
		"cur_veh_in": snappedf(cur_veh_clearance_in, 0.01) if nearest_veh_valid else -1.0,
		"min_wall_in": snappedf(min_wall_clearance_in, 0.01) if is_finite(min_wall_clearance_in) else -1.0,
		"min_veh_in": snappedf(min_veh_clearance_in, 0.01) if is_finite(min_veh_clearance_in) else -1.0,
		"min_wall_phase": min_wall_phase,
		"min_veh_phase": min_veh_phase,
		"wall_bracket": [nearest_wall_robot_pt, nearest_wall_obs_pt] if nearest_wall_valid else [],
		"veh_bracket": [nearest_veh_robot_pt, nearest_veh_obs_pt] if nearest_veh_valid else [],
	}


func update_clearance_margins(
	robot_poly: PackedVector2Array,
	plush_obstacles: Array,
	world: RulesetWorld,
	phase: String,
	is_round: bool = false,
	robot_center: Vector2 = Vector2.ZERO,
	robot_radius_in: float = 0.0
) -> void:
	if not is_round and robot_poly.size() < 3:
		return
	var r_min_x := INF
	var r_max_x := -INF
	var r_min_y := INF
	var r_max_y := -INF
	if is_round and robot_radius_in > 0.0:
		r_min_x = robot_center.x - robot_radius_in
		r_max_x = robot_center.x + robot_radius_in
		r_min_y = robot_center.y - robot_radius_in
		r_max_y = robot_center.y + robot_radius_in
	else:
		is_round = false
		for p in robot_poly:
			r_min_x = minf(r_min_x, p.x)
			r_max_x = maxf(r_max_x, p.x)
			r_min_y = minf(r_min_y, p.y)
			r_max_y = maxf(r_max_y, p.y)

	var best_wall_d := INF
	var best_wall_pa := Vector2.ZERO
	var best_wall_pb := Vector2.ZERO
	if world != null:
		var phys_barriers := world.get_physical_barriers_readonly()
		var phys_polys := world.get_physical_barrier_polygons()
		for bi in range(phys_barriers.size()):
			var b: Dictionary = phys_barriers[bi]
			var b_kind := str(b.get("kind", "wall"))
			var bx0 := float(b.get("x0", 0.0))
			var bx1 := float(b.get("x1", 96.0))
			var by0 := float(b.get("y0", 0.0))
			var by1 := float(b.get("y1", 48.0))
			if b_kind == "wall" and bx1 <= 28.5:
				continue
			if b_kind == "wall" and bx0 < 28.0 and bx1 > 28.0 and r_max_x <= 28.0:
				continue
			var b_poly: PackedVector2Array = phys_polys[bi] if bi < phys_polys.size() else SensorSuite.barrier_to_polygon(b)
			var dyaw := float(b.get("dyaw_rad", 0.0))
			var bmin_x := bx0
			var bmax_x := bx1
			var bmin_y := by0
			var bmax_y := by1
			if absf(dyaw) >= 1e-12 and not b_poly.is_empty():
				bmin_x = INF; bmax_x = -INF; bmin_y = INF; bmax_y = -INF
				for bp in b_poly:
					bmin_x = minf(bmin_x, bp.x)
					bmax_x = maxf(bmax_x, bp.x)
					bmin_y = minf(bmin_y, bp.y)
					bmax_y = maxf(bmax_y, bp.y)
			var aabb_dx := maxf(0.0, maxf(bmin_x - r_max_x, r_min_x - bmax_x))
			var aabb_dy := maxf(0.0, maxf(bmin_y - r_max_y, r_min_y - bmax_y))
			if aabb_dx * aabb_dx + aabb_dy * aabb_dy >= best_wall_d * best_wall_d:
				continue
			var cp := closest_points_circle_polygon(robot_center, robot_radius_in, b_poly) if is_round else closest_points_polygons(robot_poly, b_poly)
			var sep := maxf(0.0, float(cp["sep"]))
			if sep < best_wall_d:
				best_wall_d = sep
				best_wall_pa = cp["pa"] as Vector2
				best_wall_pb = cp["pb"] as Vector2

	if is_finite(best_wall_d):
		cur_wall_clearance_in = best_wall_d
		nearest_wall_robot_pt = best_wall_pa
		nearest_wall_obs_pt = best_wall_pb
		nearest_wall_valid = true
	else:
		cur_wall_clearance_in = -1.0
		nearest_wall_valid = false

	var best_veh_d := INF
	var best_veh_pa := Vector2.ZERO
	var best_veh_pb := Vector2.ZERO
	for obs in plush_obstacles:
		if not (obs is Dictionary):
			continue
		var obs_poly := SensorSuite.obstacle_to_polygon(obs as Dictionary)
		if obs_poly.size() < 3:
			continue
		var o_min_x := INF
		var o_max_x := -INF
		var o_min_y := INF
		var o_max_y := -INF
		for op in obs_poly:
			o_min_x = minf(o_min_x, op.x)
			o_max_x = maxf(o_max_x, op.x)
			o_min_y = minf(o_min_y, op.y)
			o_max_y = maxf(o_max_y, op.y)
		var aabb_dx := maxf(0.0, maxf(o_min_x - r_max_x, r_min_x - o_max_x))
		var aabb_dy := maxf(0.0, maxf(o_min_y - r_max_y, r_min_y - o_max_y))
		if aabb_dx * aabb_dx + aabb_dy * aabb_dy >= best_veh_d * best_veh_d:
			continue
		var cp_v := closest_points_circle_polygon(robot_center, robot_radius_in, obs_poly) if is_round else closest_points_polygons(robot_poly, obs_poly)
		var sep_v := maxf(0.0, float(cp_v["sep"]))
		if sep_v < best_veh_d:
			best_veh_d = sep_v
			best_veh_pa = cp_v["pa"] as Vector2
			best_veh_pb = cp_v["pb"] as Vector2

	if is_finite(best_veh_d):
		cur_veh_clearance_in = best_veh_d
		nearest_veh_robot_pt = best_veh_pa
		nearest_veh_obs_pt = best_veh_pb
		nearest_veh_valid = true
	else:
		cur_veh_clearance_in = -1.0
		nearest_veh_valid = false

	if phase in ["ENTER", "LAP", "TO_PIT", "EXIT_PIT"]:
		if nearest_wall_valid and cur_wall_clearance_in < min_wall_clearance_in:
			min_wall_clearance_in = cur_wall_clearance_in
			min_wall_phase = phase
		if nearest_veh_valid and cur_veh_clearance_in < min_veh_clearance_in:
			min_veh_clearance_in = cur_veh_clearance_in
			min_veh_phase = phase


static func closest_point_on_segment(p: Vector2, a: Vector2, b: Vector2) -> Vector2:
	var ab := b - a
	var l2 := ab.length_squared()
	if l2 <= 1e-12:
		return a
	return a + ab * clampf((p - a).dot(ab) / l2, 0.0, 1.0)


static func closest_points_circle_polygon(center: Vector2, radius: float, poly: PackedVector2Array) -> Dictionary:
	var n := poly.size()
	if n < 3:
		return {"sep": INF, "pa": center, "pb": Vector2.ZERO}
	var inside := true
	var best_d2 := INF
	var best_pb := poly[0]
	for i in range(n):
		var a := poly[i]
		var b := poly[(i + 1) % n]
		var cross := (b.x - a.x) * (center.y - a.y) - (b.y - a.y) * (center.x - a.x)
		if cross < 0.0:
			inside = false
		var q := closest_point_on_segment(center, a, b)
		var d2 := center.distance_squared_to(q)
		if d2 < best_d2:
			best_d2 = d2
			best_pb = q
	var d := sqrt(best_d2)
	if inside:
		return {"sep": -d - radius, "pa": center, "pb": best_pb}
	var pa := center + ((best_pb - center) / d) * radius if d > 1e-9 else center
	return {"sep": d - radius, "pa": pa, "pb": best_pb}


static func closest_points_polygons(poly_a: PackedVector2Array, poly_b: PackedVector2Array) -> Dictionary:
	if poly_a.is_empty() or poly_b.is_empty():
		return {"sep": INF, "pa": Vector2.ZERO, "pb": Vector2.ZERO}
	var best_d2 := INF
	var best_pa := poly_a[0]
	var best_pb := poly_b[0]
	var na := poly_a.size()
	var nb := poly_b.size()
	for i in range(na):
		var pa := poly_a[i]
		for j in range(nb):
			var q := closest_point_on_segment(pa, poly_b[j], poly_b[(j + 1) % nb])
			var d2 := pa.distance_squared_to(q)
			if d2 < best_d2:
				best_d2 = d2
				best_pa = pa
				best_pb = q
	for j in range(nb):
		var pb := poly_b[j]
		for i in range(na):
			var q := closest_point_on_segment(pb, poly_a[i], poly_a[(i + 1) % na])
			var d2 := pb.distance_squared_to(q)
			if d2 < best_d2:
				best_d2 = d2
				best_pa = q
				best_pb = pb
	var sep := SensorSuite.polygon_separation(poly_a, poly_b)
	if sep < 0.0:
		return {"sep": sep, "pa": best_pa, "pb": best_pb}
	return {"sep": sqrt(best_d2), "pa": best_pa, "pb": best_pb}
