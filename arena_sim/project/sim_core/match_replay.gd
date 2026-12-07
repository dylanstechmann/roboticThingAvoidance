class_name MatchReplay
extends RefCounted

## Compact 20 Hz match keyframe recorder for interactive timeline scrubbing
## and gray-wall / plush contact event jumping without mutating live Jolt physics.

const REPLAY_SCHEMA := "arena-sim/replay/1"
const SAMPLE_INTERVAL_S := 0.05
const MAX_FRAMES := 3600  # 180 s at 20 Hz

var _frames: Array[Dictionary] = []
var _contact_events: Array[Dictionary] = []
var _last_sample_time_s: float = -1.0
var _prev_wall_contact: bool = false
var _prev_vehicle_contact: bool = false
var _prev_phase: String = ""


func clear() -> void:
	_frames.clear()
	_contact_events.clear()
	_last_sample_time_s = -1.0
	_prev_wall_contact = false
	_prev_vehicle_contact = false
	_prev_phase = ""


func record_sample(
	sim_time_s: float,
	pose_in: Vector3,
	wheel_angles: Vector2,
	lift_m: float,
	gate_open: float,
	flag_up: bool,
	phase: String,
	laps: int,
	score_total: int,
	park_overlap_frac: float,
	red_xf: Transform3D,
	blue_xf: Transform3D,
	plush_xfs: Array[Transform3D],
	wall_contact: bool,
	vehicle_contact: bool,
	ekf_pose_in: Variant = null
) -> bool:
	var rising_wall := wall_contact and not _prev_wall_contact
	var rising_veh := vehicle_contact and not _prev_vehicle_contact
	var phase_changed := (not _prev_phase.is_empty()) and (phase != _prev_phase)
	_prev_wall_contact = wall_contact
	_prev_vehicle_contact = vehicle_contact
	_prev_phase = phase

	var should_record := (
		_frames.is_empty()
		or rising_wall
		or rising_veh
		or phase_changed
		or (sim_time_s - _last_sample_time_s) >= SAMPLE_INTERVAL_S - 1e-4
	)
	if not should_record:
		return false

	if _frames.size() >= MAX_FRAMES:
		_frames.pop_front()
		var shifted: Array[Dictionary] = []
		for ev in _contact_events:
			var ni := int(ev["frame_idx"]) - 1
			if ni >= 0:
				var copy_ev := ev.duplicate()
				copy_ev["frame_idx"] = ni
				shifted.append(copy_ev)
		_contact_events = shifted

	var fidx := _frames.size()
	_last_sample_time_s = sim_time_s
	var eff_ekf: Vector3 = (ekf_pose_in as Vector3) if (ekf_pose_in is Vector3) else pose_in
	_frames.append({
		"time_s": sim_time_s,
		"pose_in": pose_in,
		"ekf_pose_in": eff_ekf,
		"wheel_angles": wheel_angles,
		"lift_m": lift_m,
		"gate_open": gate_open,
		"flag_up": flag_up,
		"phase": phase,
		"laps": laps,
		"score_total": score_total,
		"park_overlap_frac": park_overlap_frac,
		"red_xf": red_xf,
		"blue_xf": blue_xf,
		"plush_xfs": plush_xfs.duplicate(),
		"wall_contact": wall_contact,
		"vehicle_contact": vehicle_contact,
	})

	if rising_wall:
		_contact_events.append({
			"frame_idx": fidx,
			"time_s": sim_time_s,
			"kind": "gray_wall",
			"lap": laps,
			"phase": phase,
		})
	if rising_veh:
		_contact_events.append({
			"frame_idx": fidx,
			"time_s": sim_time_s,
			"kind": "vehicle",
			"lap": laps,
			"phase": phase,
		})
	return true


func get_frame_count() -> int:
	return _frames.size()


func get_frame(idx: int) -> Dictionary:
	if _frames.is_empty():
		return {}
	return _frames[clampi(idx, 0, _frames.size() - 1)]


func get_trails_up_to(idx: int, min_spacing_in: float = 1.0) -> Dictionary:
	var gt := PackedVector2Array()
	var ekf := PackedVector2Array()
	if _frames.is_empty():
		return {"ground_truth": gt, "ekf": ekf}
	var last_i := clampi(idx, 0, _frames.size() - 1)
	var sp := maxf(0.1, min_spacing_in)
	for i in range(last_i + 1):
		var fr: Dictionary = _frames[i]
		var p3: Vector3 = fr.get("pose_in", Vector3.ZERO) as Vector3
		var p2 := Vector2(p3.x, p3.y)
		if is_finite(p2.x) and is_finite(p2.y):
			if gt.is_empty() or gt[gt.size() - 1].distance_to(p2) >= sp or i == last_i:
				gt.append(p2)
		var e3: Vector3 = fr.get("ekf_pose_in", p3) as Vector3
		var e2 := Vector2(e3.x, e3.y)
		if is_finite(e2.x) and is_finite(e2.y):
			if ekf.is_empty() or ekf[ekf.size() - 1].distance_to(e2) >= sp or i == last_i:
				ekf.append(e2)
	return {"ground_truth": gt, "ekf": ekf}


func get_duration_s() -> float:
	if _frames.is_empty():
		return 0.0
	return float(_frames[_frames.size() - 1].get("time_s", 0.0))


func get_contact_events() -> Array[Dictionary]:
	return _contact_events.duplicate(true)


func get_phase_spans() -> Array[Dictionary]:
	var spans: Array[Dictionary] = []
	if _frames.is_empty():
		return spans
	var cur_phase := str(_frames[0].get("phase", ""))
	var start_idx := 0
	for i in range(1, _frames.size()):
		var ph := str(_frames[i].get("phase", ""))
		if ph != cur_phase:
			spans.append({"phase": cur_phase, "start_idx": start_idx, "end_idx": i - 1})
			cur_phase = ph
			start_idx = i
	spans.append({"phase": cur_phase, "start_idx": start_idx, "end_idx": _frames.size() - 1})
	return spans


func get_timeline_markers() -> Array[Dictionary]:
	var markers: Array[Dictionary] = []
	if _frames.is_empty():
		return markers
	var prev_phase := ""
	var prev_laps := 0
	for i in range(_frames.size()):
		var fr: Dictionary = _frames[i]
		var ph := str(fr.get("phase", ""))
		var laps := int(fr.get("laps", 0))
		var t_s := float(fr.get("time_s", 0.0))
		if i > 0 and laps > prev_laps:
			markers.append({"frame_idx": i, "time_s": snappedf(t_s, 0.01), "kind": "lap", "label": "L%d" % laps})
		if ph != prev_phase:
			if ph == "ENTER":
				markers.append({"frame_idx": i, "time_s": snappedf(t_s, 0.01), "kind": "enter", "label": "ENT"})
			elif ph == "EXCHANGE":
				markers.append({"frame_idx": i, "time_s": snappedf(t_s, 0.01), "kind": "exchange", "label": "EXCH"})
			elif ph == "PARK":
				markers.append({"frame_idx": i, "time_s": snappedf(t_s, 0.01), "kind": "park", "label": "PARK"})
			elif ph == "DONE":
				markers.append({"frame_idx": i, "time_s": snappedf(t_s, 0.01), "kind": "done", "label": "DONE"})
			elif ph == "STOPPED":
				markers.append({"frame_idx": i, "time_s": snappedf(t_s, 0.01), "kind": "stopped", "label": "STOP"})
		prev_phase = ph
		prev_laps = laps
	for ev in _contact_events:
		var kind := str(ev.get("kind", ""))
		markers.append({
			"frame_idx": int(ev.get("frame_idx", 0)),
			"time_s": snappedf(float(ev.get("time_s", 0.0)), 0.01),
			"kind": kind,
			"label": "W" if kind == "gray_wall" else "V",
		})
	markers.sort_custom(func(a: Dictionary, b: Dictionary) -> bool:
		var fa := int(a["frame_idx"])
		var fb := int(b["frame_idx"])
		return fa < fb if fa != fb else str(a["kind"]) < str(b["kind"])
	)
	return markers


func find_adjacent_event_frame(cur_idx: int, direction: int) -> int:
	var markers := get_timeline_markers()
	if markers.is_empty():
		return -1
	if direction >= 0:
		for m in markers:
			var fi := int(m["frame_idx"])
			if fi > cur_idx:
				return fi
		return int(markers[0]["frame_idx"])
	for i in range(markers.size() - 1, -1, -1):
		var fi := int(markers[i]["frame_idx"])
		if fi < cur_idx:
			return fi
	return int(markers[markers.size() - 1]["frame_idx"])


func find_adjacent_contact_frame(cur_idx: int, direction: int) -> int:
	if _contact_events.is_empty():
		return -1
	if direction >= 0:
		for ev in _contact_events:
			var fi := int(ev["frame_idx"])
			if fi > cur_idx:
				return fi
		return int(_contact_events[0]["frame_idx"])
	for i in range(_contact_events.size() - 1, -1, -1):
		var fi := int(_contact_events[i]["frame_idx"])
		if fi < cur_idx:
			return fi
	return int(_contact_events[_contact_events.size() - 1]["frame_idx"])


func find_frame_for_time(target_time_s: float) -> int:
	if _frames.is_empty():
		return 0
	var lo := 0
	var hi := _frames.size() - 1
	while lo < hi:
		var mid := (lo + hi) >> 1
		if float(_frames[mid].get("time_s", 0.0)) < target_time_s:
			lo = mid + 1
		else:
			hi = mid
	return lo


func get_summary() -> Dictionary:
	var wall_cnt := 0
	var veh_cnt := 0
	for ev in _contact_events:
		if str(ev.get("kind", "")) == "gray_wall":
			wall_cnt += 1
		elif str(ev.get("kind", "")) == "vehicle":
			veh_cnt += 1
	return {
		"frame_count": _frames.size(),
		"duration_s": snappedf(get_duration_s(), 0.01),
		"contact_event_count": _contact_events.size(),
		"wall_event_count": wall_cnt,
		"vehicle_event_count": veh_cnt,
	}


static func _xf_to_arr(xf: Transform3D) -> Array[float]:
	var b := xf.basis
	var o := xf.origin
	return [
		snappedf(o.x, 0.0001), snappedf(o.y, 0.0001), snappedf(o.z, 0.0001),
		snappedf(b.x.x, 0.0001), snappedf(b.x.y, 0.0001), snappedf(b.x.z, 0.0001),
		snappedf(b.y.x, 0.0001), snappedf(b.y.y, 0.0001), snappedf(b.y.z, 0.0001),
		snappedf(b.z.x, 0.0001), snappedf(b.z.y, 0.0001), snappedf(b.z.z, 0.0001),
	]


static func _arr_to_xf(arr: Variant) -> Transform3D:
	if not (arr is Array) or (arr as Array).size() < 12:
		return Transform3D.IDENTITY
	var a: Array = arr as Array
	var bx := Vector3(float(a[3]), float(a[4]), float(a[5]))
	var by := Vector3(float(a[6]), float(a[7]), float(a[8]))
	var bz := Vector3(float(a[9]), float(a[10]), float(a[11]))
	var org := Vector3(float(a[0]), float(a[1]), float(a[2]))
	return Transform3D(Basis(bx, by, bz), org)


func export_replay_dict(meta: Dictionary = {}) -> Dictionary:
	var out_frames: Array[Dictionary] = []
	for fr in _frames:
		var p: Vector3 = fr.get("pose_in", Vector3.ZERO) as Vector3
		var ep: Vector3 = fr.get("ekf_pose_in", p) as Vector3
		var wa: Vector2 = fr.get("wheel_angles", Vector2.ZERO) as Vector2
		var px_arr: Array = []
		for pxf in (fr.get("plush_xfs", []) as Array):
			if pxf is Transform3D:
				px_arr.append(_xf_to_arr(pxf as Transform3D))
		out_frames.append({
			"time_s": snappedf(float(fr.get("time_s", 0.0)), 0.001),
			"pose_in": [snappedf(p.x, 0.001), snappedf(p.y, 0.001), snappedf(p.z, 0.0001)],
			"ekf_pose_in": [snappedf(ep.x, 0.001), snappedf(ep.y, 0.001), snappedf(ep.z, 0.0001)],
			"wheel_angles": [snappedf(wa.x, 0.001), snappedf(wa.y, 0.001)],
			"lift_m": snappedf(float(fr.get("lift_m", 0.0)), 0.0001),
			"gate_open": snappedf(float(fr.get("gate_open", 0.0)), 0.001),
			"flag_up": bool(fr.get("flag_up", false)),
			"phase": str(fr.get("phase", "")),
			"laps": int(fr.get("laps", 0)),
			"score_total": int(fr.get("score_total", 0)),
			"park_overlap_frac": snappedf(float(fr.get("park_overlap_frac", 0.0)), 0.001),
			"red_xf": _xf_to_arr(fr.get("red_xf", Transform3D.IDENTITY) as Transform3D),
			"blue_xf": _xf_to_arr(fr.get("blue_xf", Transform3D.IDENTITY) as Transform3D),
			"plush_xfs": px_arr,
			"wall_contact": bool(fr.get("wall_contact", false)),
			"vehicle_contact": bool(fr.get("vehicle_contact", false)),
		})
	return {
		"schema": REPLAY_SCHEMA,
		"provenance": "Synthetic 20 Hz Arena Sim replay recording — personal hobby/learning simulation, not physically measured hardware.",
		"meta": meta.duplicate(true),
		"summary": get_summary(),
		"contact_events": _contact_events.duplicate(true),
		"frames": out_frames,
	}


func import_replay_dict(data: Dictionary) -> Dictionary:
	if str(data.get("schema", "")) != REPLAY_SCHEMA:
		return {"ok": false, "error": "Unsupported replay schema '%s' (expected '%s')" % [str(data.get("schema", "")), REPLAY_SCHEMA]}
	var raw_frames: Variant = data.get("frames", null)
	if not (raw_frames is Array) or (raw_frames as Array).is_empty():
		return {"ok": false, "error": "Replay JSON must include a non-empty 'frames' array"}
	var arr_frames: Array = raw_frames as Array
	if arr_frames.size() > MAX_FRAMES:
		return {"ok": false, "error": "Replay exceeds MAX_FRAMES (%d)" % MAX_FRAMES}

	var parsed_frames: Array[Dictionary] = []
	var parsed_events: Array[Dictionary] = []
	var prev_wc := false
	var prev_vc := false
	for idx in range(arr_frames.size()):
		var item: Variant = arr_frames[idx]
		if not (item is Dictionary):
			return {"ok": false, "error": "Malformed replay frame at index %d" % idx}
		var fd: Dictionary = item as Dictionary
		var p_raw: Variant = fd.get("pose_in", null)
		if not (p_raw is Array) or (p_raw as Array).size() < 3:
			return {"ok": false, "error": "Missing numeric pose_in at frame %d" % idx}
		var pa: Array = p_raw as Array
		var pose := Vector3(float(pa[0]), float(pa[1]), float(pa[2]))
		if not (is_finite(pose.x) and is_finite(pose.y) and is_finite(pose.z)):
			return {"ok": false, "error": "Non-finite pose_in at frame %d" % idx}
		var ekf_pose := pose
		var ep_raw: Variant = fd.get("ekf_pose_in", null)
		if ep_raw is Array and (ep_raw as Array).size() >= 3:
			var epa: Array = ep_raw as Array
			var e_numeric := (
				(typeof(epa[0]) == TYPE_INT or typeof(epa[0]) == TYPE_FLOAT)
				and (typeof(epa[1]) == TYPE_INT or typeof(epa[1]) == TYPE_FLOAT)
				and (typeof(epa[2]) == TYPE_INT or typeof(epa[2]) == TYPE_FLOAT)
			)
			if e_numeric:
				var cand_e := Vector3(float(epa[0]), float(epa[1]), float(epa[2]))
				if is_finite(cand_e.x) and is_finite(cand_e.y) and is_finite(cand_e.z):
					ekf_pose = cand_e
		var wa_raw: Variant = fd.get("wheel_angles", [0.0, 0.0])
		var wa := Vector2(float(wa_raw[0]), float(wa_raw[1])) if (wa_raw is Array and (wa_raw as Array).size() >= 2) else Vector2.ZERO
		var pxfs: Array[Transform3D] = []
		var px_raw: Variant = fd.get("plush_xfs", [])
		if px_raw is Array:
			for pentry in (px_raw as Array):
				pxfs.append(_arr_to_xf(pentry))
		var t_s := float(fd.get("time_s", 0.0))
		var ph := str(fd.get("phase", ""))
		var laps_v := int(fd.get("laps", 0))
		var wc := bool(fd.get("wall_contact", false))
		var vc := bool(fd.get("vehicle_contact", false))
		parsed_frames.append({
			"time_s": t_s,
			"pose_in": pose,
			"ekf_pose_in": ekf_pose,
			"wheel_angles": wa,
			"lift_m": float(fd.get("lift_m", 0.0)),
			"gate_open": float(fd.get("gate_open", 0.0)),
			"flag_up": bool(fd.get("flag_up", false)),
			"phase": ph,
			"laps": laps_v,
			"score_total": int(fd.get("score_total", 0)),
			"park_overlap_frac": float(fd.get("park_overlap_frac", 0.0)),
			"red_xf": _arr_to_xf(fd.get("red_xf", null)),
			"blue_xf": _arr_to_xf(fd.get("blue_xf", null)),
			"plush_xfs": pxfs,
			"wall_contact": wc,
			"vehicle_contact": vc,
		})
		if wc and not prev_wc:
			parsed_events.append({"frame_idx": idx, "time_s": t_s, "kind": "gray_wall", "lap": laps_v, "phase": ph})
		if vc and not prev_vc:
			parsed_events.append({"frame_idx": idx, "time_s": t_s, "kind": "vehicle", "lap": laps_v, "phase": ph})
		prev_wc = wc
		prev_vc = vc

	# Atomic swap only after full validation succeeds
	_frames = parsed_frames
	_contact_events = parsed_events
	_last_sample_time_s = float(_frames[_frames.size() - 1].get("time_s", 0.0))
	_prev_wall_contact = prev_wc
	_prev_vehicle_contact = prev_vc
	_prev_phase = str(_frames[_frames.size() - 1].get("phase", ""))
	return {"ok": true, "summary": get_summary(), "meta": (data.get("meta", {}) as Dictionary).duplicate(true)}


func import_mission_log_jsonl(
	jsonl_text: String,
	cfg: RobotConfig = null,
	world: RulesetWorld = null
) -> Dictionary:
	var raw_lines := jsonl_text.split("\n")
	var clean_lines: Array[String] = []
	for ln in raw_lines:
		var s := ln.strip_edges()
		if not s.is_empty():
			clean_lines.append(s)
	if clean_lines.size() < 2:
		return {"ok": false, "error": "mission-log-v1 JSONL must contain a header line and at least 1 record"}
	if clean_lines.size() - 1 > MAX_FRAMES:
		return {"ok": false, "error": "mission-log-v1 JSONL exceeds MAX_FRAMES (%d)" % MAX_FRAMES}

	var jp_hdr := JSON.new()
	if jp_hdr.parse(clean_lines[0]) != OK or not (jp_hdr.data is Dictionary):
		return {"ok": false, "error": "Invalid mission-log-v1 header JSON on line 1"}
	var hdr: Dictionary = jp_hdr.data as Dictionary
	if int(hdr.get("v", 0)) != 1 or str(hdr.get("log", "")) != "mission":
		return {"ok": false, "error": "Unsupported mission-log header (expected v=1, log='mission')"}
	var sp_raw: Variant = hdr.get("start_pose", hdr.get("start_pose_in", null))
	if not (sp_raw is Array) or (sp_raw as Array).size() < 3:
		return {"ok": false, "error": "mission-log-v1 header missing 3-element start_pose"}
	var spa: Array = sp_raw as Array
	var start_pose := Vector3(float(spa[0]), float(spa[1]), float(spa[2]))
	if not (is_finite(start_pose.x) and is_finite(start_pose.y) and is_finite(start_pose.z)):
		return {"ok": false, "error": "mission-log-v1 header has non-finite start_pose_in"}
	var sensing := str(hdr.get("sensing", "full"))

	var ekf := EkfEstimator.new()
	var wr_in := EkfEstimator.DEFAULT_WHEEL_RADIUS_IN
	var cpr := EkfEstimator.DEFAULT_COUNTS_PER_REV
	if cfg != null:
		wr_in = (cfg.wheel_diameter_mm * 0.5) * 0.001 * RobotConfig.M_TO_IN
		cpr = maxi(1, int(roundf(float(cfg.motor_output_cpr) * 0.25)))
		ekf.configure_wheel(wr_in, cpr)
	ekf.init_pose(start_pose)

	var rings := SensorSuite.band_rings_from_catalog(null)
	var outer_ring: PackedVector2Array = rings.get("outer", PackedVector2Array()) as PackedVector2Array
	var inner_ring: PackedVector2Array = rings.get("inner", PackedVector2Array()) as PackedVector2Array
	var barriers: Array = world.barriers_in if world != null else []

	var parsed_frames: Array[Dictionary] = []
	var prev_t := -1.0
	var wheel_ang := Vector2.ZERO
	var rad_per_count := TAU / float(maxi(1, cpr))
	var phase := "WAIT_START"
	var laps := 0
	var flag_seen_up := false
	var prev_white: Array[bool] = []
	var last_pose := start_pose

	for line_i in range(1, clean_lines.size()):
		var jp_rec := JSON.new()
		if jp_rec.parse(clean_lines[line_i]) != OK or not (jp_rec.data is Dictionary):
			return {"ok": false, "error": "Invalid JSON on mission-log line %d" % (line_i + 1)}
		var rec: Dictionary = jp_rec.data as Dictionary
		if int(rec.get("v", 0)) != 1:
			return {"ok": false, "error": "Unsupported record version on line %d" % (line_i + 1)}
		var t_s := float(rec.get("t_s", rec.get("t", -1.0)))
		if not is_finite(t_s) or t_s < 0.0:
			return {"ok": false, "error": "Invalid timestamp 't_s' on line %d" % (line_i + 1)}
		var enc_v: Variant = rec.get("enc", null)
		if not (enc_v is Array) or (enc_v as Array).size() < 2:
			return {"ok": false, "error": "Missing 2-element 'enc' on line %d" % (line_i + 1)}
		var enc_a: Array = enc_v as Array
		var enc_delta := Vector2(float(enc_a[0]), float(enc_a[1]))
		var gyro := float(rec.get("gyro", 0.0))
		if not (is_finite(enc_delta.x) and is_finite(enc_delta.y) and is_finite(gyro)):
			return {"ok": false, "error": "Non-finite enc/gyro on line %d" % (line_i + 1)}
		var white_v: Variant = rec.get("white", null)
		if not (white_v is Array) or (white_v as Array).size() != 8:
			return {"ok": false, "error": "Missing 8-element 'white' on line %d" % (line_i + 1)}
		var tof_v: Variant = rec.get("tof", null)
		if not (tof_v is Array) or (tof_v as Array).size() != 4:
			return {"ok": false, "error": "Missing 4-element 'tof' on line %d" % (line_i + 1)}

		var dt := (t_s - prev_t) if prev_t >= 0.0 else 0.05
		if dt < 0.0:
			return {"ok": false, "error": "Non-monotonic timestamp on line %d" % (line_i + 1)}
		prev_t = t_s

		if line_i > 1 and dt > 0.0:
			ekf.predict(enc_delta, gyro, dt)
			if enc_delta == Vector2.ZERO:
				ekf.update_stillness(gyro)
			wheel_ang += enc_delta * rad_per_count

		var white_a: Array = white_v as Array
		var cur_white: Array[bool] = []
		for wb in white_a:
			cur_white.append(bool(wb))
		if sensing == "full":
			var changes_v: Variant = rec.get("changes", [])
			if changes_v is Array and not (changes_v as Array).is_empty():
				for ch in (changes_v as Array):
					if ch is Array and (ch as Array).size() >= 2:
						var ci := int((ch as Array)[0])
						if ci >= 0 and ci < SensorSuite.REFLECTANCE_OFFSETS.size():
							ekf.update_line_crossing(SensorSuite.REFLECTANCE_OFFSETS[ci], bool((ch as Array)[1]), outer_ring, inner_ring)
			elif prev_white.size() == 8:
				for ci in range(8):
					if cur_white[ci] != prev_white[ci]:
						ekf.update_line_crossing(SensorSuite.REFLECTANCE_OFFSETS[ci], cur_white[ci], outer_ring, inner_ring)
		prev_white = cur_white

		if not barriers.is_empty():
			var tof_a: Array = tof_v as Array
			for ri in range(mini(4, SensorSuite.EKF_WALL_RAYS.size())):
				var rv: Variant = tof_a[ri]
				if rv != null and (typeof(rv) == TYPE_FLOAT or typeof(rv) == TYPE_INT):
					var d_in := float(rv)
					if is_finite(d_in) and d_in >= 0.0:
						var wr_spec: Dictionary = SensorSuite.EKF_WALL_RAYS[ri]
						ekf.update_range_wall(
							Vector2(float(wr_spec["forward_in"]), float(wr_spec["lateral_in"])),
							float(wr_spec["angle_rad"]),
							d_in,
							barriers
						)

		var obs_v: Variant = rec.get("obs", {})
		var obs: Dictionary = (obs_v as Dictionary) if (obs_v is Dictionary) else {}
		if bool(obs.get("estop", false)):
			phase = "STOPPED"
		elif phase != "STOPPED" and phase != "DONE":
			if phase == "WAIT_START":
				if bool(obs.get("flag_up", false)):
					flag_seen_up = true
					phase = "ENTER"
				elif bool(obs.get("start_switch", false)):
					phase = "SWITCH_HOLD"
			elif phase == "SWITCH_HOLD":
				if bool(obs.get("checker_crossing", false)):
					phase = "LAP"
			elif phase == "ENTER":
				if bool(obs.get("checker_crossing", false)):
					phase = "LAP"
			elif phase == "LAP":
				if bool(obs.get("checker_crossing", false)):
					laps += 1
					if laps == 2:
						phase = "TO_PIT"
					elif laps >= 3:
						phase = "PARK"
			elif phase == "TO_PIT":
				if bool(obs.get("at_pit_box", false)):
					phase = "EXCHANGE"
			elif phase == "EXCHANGE":
				if bool(obs.get("exchange_done", false)) or bool(obs.get("exchange_failed", false)):
					phase = "EXIT_PIT"
			elif phase == "EXIT_PIT":
				if bool(obs.get("checker_crossing", false)):
					phase = "LAP"
			elif phase == "PARK":
				if bool(obs.get("in_assigned_box", false)):
					phase = "DONE"

		last_pose = ekf.get_pose_in()
		var est_score := laps * 50 + (15 if phase == "DONE" else 0) + (10 if flag_seen_up else 0)
		parsed_frames.append({
			"time_s": t_s,
			"pose_in": last_pose,
			"ekf_pose_in": last_pose,
			"wheel_angles": wheel_ang,
			"lift_m": 0.045 if (phase in ["LAP", "EXIT_PIT", "PARK", "DONE"]) else 0.0,
			"gate_open": 1.0 if phase == "EXCHANGE" else 0.0,
			"flag_up": flag_seen_up or (phase != "WAIT_START"),
			"phase": phase,
			"laps": laps,
			"score_total": est_score,
			"park_overlap_frac": 0.85 if phase == "DONE" else 0.0,
			"red_xf": Transform3D.IDENTITY,
			"blue_xf": Transform3D.IDENTITY,
			"plush_xfs": [] as Array[Transform3D],
			"wall_contact": false,
			"vehicle_contact": false,
		})

	# Atomic swap only after every record parses cleanly
	_frames = parsed_frames
	_contact_events.clear()
	_last_sample_time_s = float(_frames[_frames.size() - 1].get("time_s", 0.0))
	_prev_wall_contact = false
	_prev_vehicle_contact = false
	_prev_phase = phase
	return {
		"ok": true,
		"source_schema": "mission-log-v1",
		"sensing": sensing,
		"final_phase": phase,
		"laps": laps,
		"final_pose_in": [snappedf(last_pose.x, 0.01), snappedf(last_pose.y, 0.01), snappedf(last_pose.z, 0.001)],
		"summary": get_summary(),
	}
