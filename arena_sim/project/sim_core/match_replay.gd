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


func should_record_sample(
	sim_time_s: float,
	phase: String,
	wall_contact: bool,
	vehicle_contact: bool
) -> bool:
	var rising_wall := wall_contact and not _prev_wall_contact
	var rising_veh := vehicle_contact and not _prev_vehicle_contact
	var phase_changed := (not _prev_phase.is_empty()) and (phase != _prev_phase)
	return (
		_frames.is_empty()
		or rising_wall
		or rising_veh
		or phase_changed
		or (sim_time_s - _last_sample_time_s) >= SAMPLE_INTERVAL_S - 1e-4
	)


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
	ekf_pose_in: Variant = null,
	extra: Dictionary = {}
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
	var p_lin_vels: Array[Vector3] = _copy_v3_array(extra.get("plush_lin_vels", []))
	var p_ang_vels: Array[Vector3] = _copy_v3_array(extra.get("plush_ang_vels", []))
	var cp_raw: Variant = extra.get("checkpoint", {})
	var cp_dict: Dictionary = (cp_raw as Dictionary).duplicate() if (cp_raw is Dictionary) else {}
	var r_xf_v: Variant = extra.get("robot_xf", Transform3D.IDENTITY)
	var r_xf: Transform3D = (r_xf_v as Transform3D) if (r_xf_v is Transform3D) else Transform3D.IDENTITY
	var r_lv_v: Variant = extra.get("robot_lin_vel", Vector3.ZERO)
	var r_av_v: Variant = extra.get("robot_ang_vel", Vector3.ZERO)
	var red_lv_v: Variant = extra.get("red_lin_vel", Vector3.ZERO)
	var red_av_v: Variant = extra.get("red_ang_vel", Vector3.ZERO)
	var blue_lv_v: Variant = extra.get("blue_lin_vel", Vector3.ZERO)
	var blue_av_v: Variant = extra.get("blue_ang_vel", Vector3.ZERO)
	_frames.append({
		"time_s": sim_time_s,
		"pose_in": pose_in,
		"ekf_pose_in": eff_ekf,
		"wheel_angles": wheel_angles,
		"lift_m": lift_m,
		"gate_open": gate_open,
		"flag_up": flag_up,
		"start_flag_up": bool(extra.get("start_flag_up", false)),
		"phase": phase,
		"laps": laps,
		"score_total": score_total,
		"park_overlap_frac": park_overlap_frac,
		"robot_xf": r_xf,
		"robot_lin_vel": (r_lv_v as Vector3) if (r_lv_v is Vector3) else Vector3.ZERO,
		"robot_ang_vel": (r_av_v as Vector3) if (r_av_v is Vector3) else Vector3.ZERO,
		"red_xf": red_xf,
		"red_lin_vel": (red_lv_v as Vector3) if (red_lv_v is Vector3) else Vector3.ZERO,
		"red_ang_vel": (red_av_v as Vector3) if (red_av_v is Vector3) else Vector3.ZERO,
		"blue_xf": blue_xf,
		"blue_lin_vel": (blue_lv_v as Vector3) if (blue_lv_v is Vector3) else Vector3.ZERO,
		"blue_ang_vel": (blue_av_v as Vector3) if (blue_av_v is Vector3) else Vector3.ZERO,
		"plush_xfs": plush_xfs.duplicate(),
		"plush_lin_vels": p_lin_vels,
		"plush_ang_vels": p_ang_vels,
		"wall_contact": wall_contact,
		"vehicle_contact": vehicle_contact,
		"checkpoint": cp_dict,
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


func truncate_after(frame_idx: int) -> Dictionary:
	if _frames.is_empty():
		return {"ok": false, "error": "No recorded replay frames to truncate", "frame_count": 0}
	var keep_last := clampi(frame_idx, 0, _frames.size() - 1)
	_frames = _frames.slice(0, keep_last + 1)
	var kept_events: Array[Dictionary] = []
	for ev in _contact_events:
		if int(ev.get("frame_idx", -1)) <= keep_last:
			kept_events.append(ev.duplicate())
	_contact_events = kept_events
	var last_fr: Dictionary = _frames[keep_last]
	_last_sample_time_s = float(last_fr.get("time_s", 0.0))
	_prev_wall_contact = bool(last_fr.get("wall_contact", false))
	_prev_vehicle_contact = bool(last_fr.get("vehicle_contact", false))
	_prev_phase = str(last_fr.get("phase", ""))
	return {
		"ok": true,
		"frame_count": _frames.size(),
		"truncated_at": keep_last,
		"last_time_s": _last_sample_time_s,
	}


func fork_from_frame(frame_idx: int) -> Dictionary:
	return truncate_after(frame_idx)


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


static func _v3_to_arr(v: Vector3) -> Array[float]:
	return [snappedf(v.x, 0.0001), snappedf(v.y, 0.0001), snappedf(v.z, 0.0001)]


static func _arr_to_v3(raw: Variant) -> Vector3:
	if not (raw is Array) or (raw as Array).size() < 3:
		return Vector3.ZERO
	var a: Array = raw as Array
	for i in range(3):
		if typeof(a[i]) != TYPE_INT and typeof(a[i]) != TYPE_FLOAT:
			return Vector3.ZERO
	var v := Vector3(float(a[0]), float(a[1]), float(a[2]))
	return v if (is_finite(v.x) and is_finite(v.y) and is_finite(v.z)) else Vector3.ZERO


static func _copy_v3_array(raw: Variant) -> Array[Vector3]:
	var out: Array[Vector3] = []
	if raw is Array:
		for item in (raw as Array):
			if item is Vector3:
				out.append(item as Vector3)
			elif item is Array:
				out.append(_arr_to_v3(item))
	return out


static func _v3_list_to_arr(raw: Variant) -> Array:
	var out: Array = []
	if raw is Array:
		for item in (raw as Array):
			if item is Vector3:
				out.append(_v3_to_arr(item as Vector3))
	return out


static func _gd_to_json(val: Variant) -> Variant:
	if val is Vector2:
		var v2 := val as Vector2
		return [v2.x, v2.y]
	if val is Vector3:
		var v3 := val as Vector3
		return [v3.x, v3.y, v3.z]
	if val is Vector2i:
		var v2i := val as Vector2i
		return [v2i.x, v2i.y]
	if val is PackedVector2Array:
		var arr: Array = []
		for p in (val as PackedVector2Array):
			arr.append([snappedf(p.x, 0.0001), snappedf(p.y, 0.0001)])
		return arr
	if val is Array:
		var out_a: Array = []
		for item in (val as Array):
			out_a.append(_gd_to_json(item))
		return out_a
	if val is Dictionary:
		var out_d: Dictionary = {}
		for k in (val as Dictionary).keys():
			out_d[k] = _gd_to_json((val as Dictionary)[k])
		return out_d
	if val is float:
		var f := float(val)
		if is_nan(f):
			return 0.0
		if is_inf(f):
			return 1e30 if f > 0.0 else -1e30
	return val


static func _routes_pts_equal(a: Dictionary, b: Dictionary) -> bool:
	if a.size() != b.size():
		return false
	for k in a.keys():
		if not b.has(k):
			return false
		if a[k] != b[k]:
			return false
	return true


func export_replay_dict(meta: Dictionary = {}) -> Dictionary:
	var out_frames: Array[Dictionary] = []
	var prev_routes_pts: Dictionary = {}
	for fr in _frames:
		var p: Vector3 = fr.get("pose_in", Vector3.ZERO) as Vector3
		var ep: Vector3 = fr.get("ekf_pose_in", p) as Vector3
		var wa: Vector2 = fr.get("wheel_angles", Vector2.ZERO) as Vector2
		var px_arr: Array = []
		for pxf in (fr.get("plush_xfs", []) as Array):
			if pxf is Transform3D:
				px_arr.append(_xf_to_arr(pxf as Transform3D))
		var frame_out: Dictionary = {
			"time_s": snappedf(float(fr.get("time_s", 0.0)), 0.001),
			"pose_in": [snappedf(p.x, 0.001), snappedf(p.y, 0.001), snappedf(p.z, 0.0001)],
			"ekf_pose_in": [snappedf(ep.x, 0.001), snappedf(ep.y, 0.001), snappedf(ep.z, 0.0001)],
			"wheel_angles": [snappedf(wa.x, 0.001), snappedf(wa.y, 0.001)],
			"lift_m": snappedf(float(fr.get("lift_m", 0.0)), 0.0001),
			"gate_open": snappedf(float(fr.get("gate_open", 0.0)), 0.001),
			"flag_up": bool(fr.get("flag_up", false)),
			"start_flag_up": bool(fr.get("start_flag_up", false)),
			"phase": str(fr.get("phase", "")),
			"laps": int(fr.get("laps", 0)),
			"score_total": int(fr.get("score_total", 0)),
			"park_overlap_frac": snappedf(float(fr.get("park_overlap_frac", 0.0)), 0.001),
			"robot_xf": _xf_to_arr(fr.get("robot_xf", Transform3D.IDENTITY) as Transform3D),
			"robot_lin_vel": _v3_to_arr(fr.get("robot_lin_vel", Vector3.ZERO) as Vector3),
			"robot_ang_vel": _v3_to_arr(fr.get("robot_ang_vel", Vector3.ZERO) as Vector3),
			"red_xf": _xf_to_arr(fr.get("red_xf", Transform3D.IDENTITY) as Transform3D),
			"red_lin_vel": _v3_to_arr(fr.get("red_lin_vel", Vector3.ZERO) as Vector3),
			"red_ang_vel": _v3_to_arr(fr.get("red_ang_vel", Vector3.ZERO) as Vector3),
			"blue_xf": _xf_to_arr(fr.get("blue_xf", Transform3D.IDENTITY) as Transform3D),
			"blue_lin_vel": _v3_to_arr(fr.get("blue_lin_vel", Vector3.ZERO) as Vector3),
			"blue_ang_vel": _v3_to_arr(fr.get("blue_ang_vel", Vector3.ZERO) as Vector3),
			"plush_xfs": px_arr,
			"plush_lin_vels": _v3_list_to_arr(fr.get("plush_lin_vels", [])),
			"plush_ang_vels": _v3_list_to_arr(fr.get("plush_ang_vels", [])),
			"wall_contact": bool(fr.get("wall_contact", false)),
			"vehicle_contact": bool(fr.get("vehicle_contact", false)),
		}
		var cp_v: Variant = fr.get("checkpoint", {})
		if cp_v is Dictionary and not (cp_v as Dictionary).is_empty():
			var cp_d := (cp_v as Dictionary).duplicate()
			var rp_v: Variant = cp_d.get("routes_pts", null)
			if rp_v is Dictionary:
				var rp_d := rp_v as Dictionary
				if _routes_pts_equal(rp_d, prev_routes_pts):
					cp_d.erase("routes_pts")
					cp_d["routes_pts_inherited"] = true
				else:
					prev_routes_pts = rp_d
			frame_out["checkpoint"] = _gd_to_json(cp_d)
		out_frames.append(frame_out)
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
	var prev_routes_pts: Dictionary = {}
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
		var plvs: Array[Vector3] = _copy_v3_array(fd.get("plush_lin_vels", []))
		var pavs: Array[Vector3] = _copy_v3_array(fd.get("plush_ang_vels", []))
		var cp_parsed: Dictionary = {}
		var cp_in: Variant = fd.get("checkpoint", null)
		if cp_in is Dictionary:
			cp_parsed = (cp_in as Dictionary).duplicate(true)
			if bool(cp_parsed.get("routes_pts_inherited", false)) and not prev_routes_pts.is_empty():
				cp_parsed["routes_pts"] = prev_routes_pts
				cp_parsed.erase("routes_pts_inherited")
			elif cp_parsed.get("routes_pts", null) is Dictionary:
				var raw_rp: Dictionary = cp_parsed["routes_pts"] as Dictionary
				var conv_rp: Dictionary = {}
				for rk in raw_rp.keys():
					var pv := PackedVector2Array()
					if raw_rp[rk] is PackedVector2Array:
						pv = raw_rp[rk] as PackedVector2Array
					elif raw_rp[rk] is Array:
						for pt_v in (raw_rp[rk] as Array):
							if pt_v is Array and (pt_v as Array).size() >= 2:
								pv.append(Vector2(float(pt_v[0]), float(pt_v[1])))
					conv_rp[rk] = pv
				cp_parsed["routes_pts"] = conv_rp
				prev_routes_pts = conv_rp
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
			"start_flag_up": bool(fd.get("start_flag_up", false)),
			"phase": ph,
			"laps": laps_v,
			"score_total": int(fd.get("score_total", 0)),
			"park_overlap_frac": float(fd.get("park_overlap_frac", 0.0)),
			"robot_xf": _arr_to_xf(fd.get("robot_xf", null)),
			"robot_lin_vel": _arr_to_v3(fd.get("robot_lin_vel", null)),
			"robot_ang_vel": _arr_to_v3(fd.get("robot_ang_vel", null)),
			"red_xf": _arr_to_xf(fd.get("red_xf", null)),
			"red_lin_vel": _arr_to_v3(fd.get("red_lin_vel", null)),
			"red_ang_vel": _arr_to_v3(fd.get("red_ang_vel", null)),
			"blue_xf": _arr_to_xf(fd.get("blue_xf", null)),
			"blue_lin_vel": _arr_to_v3(fd.get("blue_lin_vel", null)),
			"blue_ang_vel": _arr_to_v3(fd.get("blue_ang_vel", null)),
			"plush_xfs": pxfs,
			"plush_lin_vels": plvs,
			"plush_ang_vels": pavs,
			"wall_contact": wc,
			"vehicle_contact": vc,
			"checkpoint": cp_parsed,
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
	if jsonl_text.length() > SimImportGuards.MAX_IMPORT_BYTES:
		return {"ok": false, "error": "Mission log JSONL exceeds 10 MiB safety limit"}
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
	var use_lines := sensing in ["full", "lines_only"]
	var use_ranges := sensing in ["full", "ranges_only"]
	var nominal_dt := float(hdr.get("dt_s", 0.05))
	if not is_finite(nominal_dt) or nominal_dt <= 0.0:
		return {"ok": false, "error": "mission-log-v1 header needs a positive dt_s"}
	# The board's estimator counts every record as one nominal step, even when its loop ran late.
	var from_board := str(hdr.get("preset", "")) == "mission_v2"
	# Both supervisors ignore a crossing that comes too soon after the last one. The board allows half the distance.
	var min_lap_m := 0.85 * float(hdr.get("lap_length_m", 0.0)) * (0.5 if from_board else 1.0)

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
	var cfg_len_in := cfg.chassis_length_in if cfg != null else 10.0
	var cfg_wid_in := cfg.chassis_width_in if cfg != null else 10.0
	var cfg_shape := cfg.chassis_shape if cfg != null else "square"
	var replay_refl_offsets := SensorSuite.get_reflectance_offsets(cfg_len_in, cfg_wid_in, cfg_shape)
	var replay_ekf_wall_rays := SensorSuite.get_ekf_wall_rays(cfg_len_in, cfg_wid_in, cfg_shape)

	var parsed_frames: Array[Dictionary] = []
	var prev_t := -1.0
	var clock_start := 0.0
	var wheel_ang := Vector2.ZERO
	var rad_per_count := TAU / float(maxi(1, cpr))
	var phase := "WAIT_START"
	var laps := 0
	var flag_seen_up := false
	var prev_white: Array[bool] = []
	var lap_start_m := 0.0
	var last_pose := start_pose

	for line_i in range(1, clean_lines.size()):
		var jp_rec := JSON.new()
		if jp_rec.parse(clean_lines[line_i]) != OK or not (jp_rec.data is Dictionary):
			return {"ok": false, "error": "Invalid JSON on mission-log line %d" % (line_i + 1)}
		var rec: Dictionary = jp_rec.data as Dictionary
		if int(rec.get("v", 0)) != 1:
			return {"ok": false, "error": "Unsupported record version on line %d" % (line_i + 1)}
		# The replay starts from the start pose and adds up every record, so one missing record makes it wrong.
		var seq := int(rec.get("seq", -1))
		if seq != line_i - 1:
			if line_i == 1 and seq > 0:
				return {"ok": false, "error": "The log's first %d records are missing, so it cannot be replayed from its start pose" % seq}
			return {"ok": false, "error": "Expected record %d on line %d but found %d. Records are missing or out of order" % [line_i - 1, line_i + 1, seq]}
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

		var dt := (t_s - prev_t) if prev_t >= 0.0 else nominal_dt
		if dt < 0.0:
			return {"ok": false, "error": "Non-monotonic timestamp on line %d" % (line_i + 1)}
		prev_t = t_s
		if from_board:
			dt = nominal_dt
			if line_i == 1:
				clock_start = t_s  # its clock runs since it was switched on

		# The first record counts too: the robot learns its gyro bias from the steps before it moves.
		if dt > 0.0:
			ekf.predict(enc_delta, gyro, dt)
			if enc_delta == Vector2.ZERO:
				ekf.update_stillness(gyro)
			wheel_ang += enc_delta * rad_per_count

		var white_a: Array = white_v as Array
		var cur_white: Array[bool] = []
		for wb in white_a:
			cur_white.append(bool(wb))
		if use_lines:
			var changes_v: Variant = rec.get("changes", [])
			if changes_v is Array and not (changes_v as Array).is_empty():
				for ch in (changes_v as Array):
					# The schema lists sensor numbers. An older form also gave the new color: [sensor, is_white].
					var with_color := ch is Array and (ch as Array).size() >= 2
					var ci := int((ch as Array)[0]) if with_color else (int(ch) if ch is float or ch is int else -1)
					if ci >= 0 and ci < replay_refl_offsets.size():
						var turned_white := bool((ch as Array)[1]) if with_color else cur_white[ci]
						ekf.update_line_crossing(replay_refl_offsets[ci], turned_white, outer_ring, inner_ring)
			elif prev_white.size() == 8:
				for ci in range(8):
					if cur_white[ci] != prev_white[ci]:
						ekf.update_line_crossing(replay_refl_offsets[ci], cur_white[ci], outer_ring, inner_ring)
		prev_white = cur_white

		if use_ranges and not barriers.is_empty():
			var tof_a: Array = tof_v as Array
			for ri in range(mini(4, replay_ekf_wall_rays.size())):
				var rv: Variant = tof_a[ri]
				if rv != null and (typeof(rv) == TYPE_FLOAT or typeof(rv) == TYPE_INT):
					var d_in := float(rv)
					if is_finite(d_in) and d_in >= 0.0:
						var wr_spec: Dictionary = replay_ekf_wall_rays[ri]
						ekf.update_range_wall(
							Vector2(float(wr_spec["forward_in"]), float(wr_spec["lateral_in"])),
							float(wr_spec["angle_rad"]),
							d_in,
							barriers
						)

		var obs_v: Variant = rec.get("obs", {})
		var obs: Dictionary = (obs_v as Dictionary) if (obs_v is Dictionary) else {}
		var crossing := bool(obs.get("checker_crossing", false))
		var logged_state := str(rec.get("state", ""))
		if logged_state in MissionController.PHASE_ORDER:
			# The robot's supervisor decides when a phase ends, so follow the phases it logged.
			var odometry_m := float(obs.get("odometry_m", 0.0))
			if crossing and phase in ["ENTER", "EXIT_PIT"]:
				lap_start_m = odometry_m
			elif crossing and phase == "LAP" and odometry_m - lap_start_m >= min_lap_m:
				laps += 1
				lap_start_m = odometry_m
			if phase == "WAIT_START" and logged_state == "ENTER":
				flag_seen_up = true
			phase = logged_state
		elif bool(obs.get("estop", false)):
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
			"time_s": t_s - clock_start,
			"pose_in": last_pose,
			"ekf_pose_in": last_pose,
			"wheel_angles": wheel_ang,
			"lift_m": 0.045 if (phase in ["LAP", "EXIT_PIT", "PARK", "DONE"]) else 0.0,
			"gate_open": 1.0 if phase == "EXCHANGE" else 0.0,
			"flag_up": flag_seen_up or (phase != "WAIT_START"),
			"start_flag_up": flag_seen_up or (phase != "WAIT_START"),
			"phase": phase,
			"laps": laps,
			"score_total": est_score,
			"park_overlap_frac": 0.85 if phase == "DONE" else 0.0,
			"robot_xf": Transform3D.IDENTITY,
			"robot_lin_vel": Vector3.ZERO,
			"robot_ang_vel": Vector3.ZERO,
			"red_xf": Transform3D.IDENTITY,
			"red_lin_vel": Vector3.ZERO,
			"red_ang_vel": Vector3.ZERO,
			"blue_xf": Transform3D.IDENTITY,
			"blue_lin_vel": Vector3.ZERO,
			"blue_ang_vel": Vector3.ZERO,
			"plush_xfs": [] as Array[Transform3D],
			"plush_lin_vels": [] as Array[Vector3],
			"plush_ang_vels": [] as Array[Vector3],
			"wall_contact": false,
			"vehicle_contact": false,
			"checkpoint": {},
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


func build_reference_ghost_snapshot(meta: Dictionary = {}, min_spacing_in: float = 1.0) -> Dictionary:
	if _frames.is_empty():
		return {}
	var last_idx := _frames.size() - 1
	var last_fr: Dictionary = _frames[last_idx]
	var trails := get_trails_up_to(last_idx, min_spacing_in)
	var trail_pts: PackedVector2Array = trails.get("ground_truth", PackedVector2Array()) as PackedVector2Array
	var summary := get_summary()

	# Build compact ~0.25 s time-pose-score samples for live split-delta matching
	var samples: Array[Dictionary] = []
	var wc_cum := 0
	var vc_cum := 0
	var prev_wc := false
	var prev_vc := false
	var last_sample_t := -1.0
	for i in range(_frames.size()):
		var fr: Dictionary = _frames[i]
		var wc := bool(fr.get("wall_contact", false))
		var vc := bool(fr.get("vehicle_contact", false))
		if wc and not prev_wc:
			wc_cum += 1
		if vc and not prev_vc:
			vc_cum += 1
		prev_wc = wc
		prev_vc = vc
		var t_s := float(fr.get("time_s", 0.0))
		if i == 0 or i == last_idx or (t_s - last_sample_t) >= 0.249:
			last_sample_t = t_s
			var p3: Vector3 = fr.get("pose_in", Vector3.ZERO) as Vector3
			samples.append({
				"t": snappedf(t_s, 0.01),
				"x": snappedf(p3.x, 0.02),
				"y": snappedf(p3.y, 0.02),
				"yaw": snappedf(p3.z, 0.001),
				"score": int(fr.get("score_total", 0)),
				"laps": int(fr.get("laps", 0)),
				"phase": str(fr.get("phase", "")),
				"wc": wc_cum,
				"vc": vc_cum,
			})

	var dur_s := snappedf(get_duration_s(), 0.01)
	var final_score := int(meta.get("score_total", last_fr.get("score_total", 0)))
	var final_phase := str(meta.get("final_phase", last_fr.get("phase", "")))
	var final_laps := int(meta.get("laps", last_fr.get("laps", 0)))
	var wall_cnt := int(meta.get("wall_contacts", summary.get("wall_event_count", wc_cum)))
	var veh_cnt := int(meta.get("vehicle_contacts", summary.get("vehicle_event_count", vc_cum)))
	var min_wall := float(meta.get("min_wall_clearance_in", -1.0))
	var min_veh := float(meta.get("min_veh_clearance_in", -1.0))
	var custom_lbl := str(meta.get("label", "")).strip_edges()
	var ctrl_s := str(meta.get("controller_mode", "run"))
	var chassis_s := str(meta.get("chassis_id", ""))
	var default_w_in := 8.5 if chassis_s.contains("8_5") else 10.0
	var raw_w_in := float(meta.get("chassis_width_in", default_w_in))
	var chassis_w_in := clampf(raw_w_in, 4.0, 14.0) if (is_finite(raw_w_in) and raw_w_in > 0.0) else default_w_in
	var seed_v := int(meta.get("seed", 100))
	if custom_lbl.is_empty():
		var short_c := ctrl_s.replace("_policy", "").replace("rl_compact_8_5", "rl_8.5").replace("rl_single_plush", "rl_cem")
		custom_lbl = "%s #%d · %d/390 · %.1fs" % [short_c, seed_v, final_score, dur_s]

	return {
		"label": custom_lbl,
		"source": str(meta.get("source", "live")),
		"world_id": str(meta.get("world_id", "")),
		"seed": seed_v,
		"obstacle_preset": str(meta.get("obstacle_preset", "")),
		"controller_mode": ctrl_s,
		"chassis_id": chassis_s,
		"chassis_width_in": snappedf(chassis_w_in, 0.01),
		"hardware_noise_profile": str(meta.get("hardware_noise_profile", "nominal")),
		"frame_count": _frames.size(),
		"duration_s": dur_s,
		"final_phase": final_phase,
		"laps": final_laps,
		"score_total": final_score,
		"wall_contacts": wall_cnt,
		"vehicle_contacts": veh_cnt,
		"total_contacts": wall_cnt + veh_cnt,
		"min_wall_clearance_in": snappedf(min_wall, 0.001) if (is_finite(min_wall) and min_wall >= 0.0) else -1.0,
		"min_veh_clearance_in": snappedf(min_veh, 0.001) if (is_finite(min_veh) and min_veh >= 0.0) else -1.0,
		"trail_points": trail_pts,
		"samples": samples,
	}


static func sample_ghost_at_time(ghost: Dictionary, target_t: float) -> Dictionary:
	var raw_samples: Variant = ghost.get("samples", [])
	if not (raw_samples is Array) or (raw_samples as Array).is_empty():
		return {}
	var arr: Array = raw_samples as Array
	var n := arr.size()
	var t_clamped := maxf(0.0, target_t) if is_finite(target_t) else 0.0
	var s0: Dictionary = arr[0] as Dictionary
	if n == 1 or t_clamped <= float(s0.get("t", 0.0)):
		return {
			"time_s": float(s0.get("t", 0.0)),
			"pose_in": Vector3(float(s0.get("x", 0.0)), float(s0.get("y", 0.0)), float(s0.get("yaw", 0.0))),
			"score_total": int(s0.get("score", 0)),
			"laps": int(s0.get("laps", 0)),
			"phase": str(s0.get("phase", "")),
			"wall_contacts": int(s0.get("wc", 0)),
			"vehicle_contacts": int(s0.get("vc", 0)),
		}
	var s_last: Dictionary = arr[n - 1] as Dictionary
	if t_clamped >= float(s_last.get("t", 0.0)):
		return {
			"time_s": float(s_last.get("t", 0.0)),
			"pose_in": Vector3(float(s_last.get("x", 0.0)), float(s_last.get("y", 0.0)), float(s_last.get("yaw", 0.0))),
			"score_total": int(s_last.get("score", 0)),
			"laps": int(s_last.get("laps", 0)),
			"phase": str(s_last.get("phase", "")),
			"wall_contacts": int(s_last.get("wc", 0)),
			"vehicle_contacts": int(s_last.get("vc", 0)),
		}
	var lo := 0
	var hi := n - 2
	while lo < hi:
		var mid := (lo + hi) >> 1
		var sm: Dictionary = arr[mid + 1] as Dictionary
		if float(sm.get("t", 0.0)) < t_clamped:
			lo = mid + 1
		else:
			hi = mid
	var a: Dictionary = arr[lo] as Dictionary
	var b: Dictionary = arr[lo + 1] as Dictionary
	var ta := float(a.get("t", 0.0))
	var tb := float(b.get("t", ta))
	var u := clampf((t_clamped - ta) / maxf(1e-6, tb - ta), 0.0, 1.0)
	var yaw_a := float(a.get("yaw", 0.0))
	var yaw_b := float(b.get("yaw", yaw_a))
	var dyaw := SensorSuite.wrap_angle(yaw_b - yaw_a)
	return {
		"time_s": t_clamped,
		"pose_in": Vector3(
			lerpf(float(a.get("x", 0.0)), float(b.get("x", 0.0)), u),
			lerpf(float(a.get("y", 0.0)), float(b.get("y", 0.0)), u),
			SensorSuite.wrap_angle(yaw_a + dyaw * u)
		),
		"score_total": int(a.get("score", 0)),
		"laps": int(a.get("laps", 0)),
		"phase": str(a.get("phase", "")),
		"wall_contacts": int(a.get("wc", 0)),
		"vehicle_contacts": int(a.get("vc", 0)),
	}


static func compute_split_delta(ghost: Dictionary, current: Dictionary, visible_flag: bool = false) -> Dictionary:
	if ghost.is_empty():
		return {
			"pinned": false,
			"visible": false,
			"label": "",
		}
	var cur_t := float(current.get("sim_time_s", 0.0))
	var cur_score := int(current.get("score_total", 0))
	var cur_wall_c := int(current.get("wall_contacts", 0))
	var cur_veh_c := int(current.get("vehicle_contacts", 0))
	var cur_total_c := cur_wall_c + cur_veh_c
	var cur_min_wall := float(current.get("min_wall_clearance_in", -1.0))
	var cur_min_veh := float(current.get("min_veh_clearance_in", -1.0))
	var cur_pose: Vector3 = current.get("pose_in", Vector3.ZERO) as Vector3 if (current.get("pose_in", null) is Vector3) else Vector3.ZERO
	var cur_phase := str(current.get("phase", ""))

	var ref_score := int(ghost.get("score_total", 0))
	var ref_dur := float(ghost.get("duration_s", 0.0))
	var ref_wall_c := int(ghost.get("wall_contacts", 0))
	var ref_veh_c := int(ghost.get("vehicle_contacts", 0))
	var ref_total_c := ref_wall_c + ref_veh_c
	var ref_min_wall := float(ghost.get("min_wall_clearance_in", -1.0))
	var ref_min_veh := float(ghost.get("min_veh_clearance_in", -1.0))

	var matched := sample_ghost_at_time(ghost, cur_t)
	var ghost_pose: Vector3 = matched.get("pose_in", Vector3.ZERO) as Vector3 if (matched.get("pose_in", null) is Vector3) else Vector3.ZERO
	var spatial_gap := Vector2(cur_pose.x - ghost_pose.x, cur_pose.y - ghost_pose.y).length() if not matched.is_empty() else 0.0

	var has_wall_delta := cur_min_wall >= 0.0 and ref_min_wall >= 0.0
	var has_veh_delta := cur_min_veh >= 0.0 and ref_min_veh >= 0.0
	var wall_delta := snappedf(cur_min_wall - ref_min_wall, 0.001) if has_wall_delta else 0.0
	var veh_delta := snappedf(cur_min_veh - ref_min_veh, 0.001) if has_veh_delta else 0.0
	var trail_pts: PackedVector2Array = ghost.get("trail_points", PackedVector2Array()) as PackedVector2Array if (ghost.get("trail_points", null) is PackedVector2Array) else PackedVector2Array()

	var ref_world := str(ghost.get("world_id", ""))
	var ref_seed := int(ghost.get("seed", 100))
	var ref_obs := str(ghost.get("obstacle_preset", ""))
	var ref_chassis := str(ghost.get("chassis_id", ""))
	var ref_w_default := 8.5 if ref_chassis.contains("8_5") else 10.0
	var ref_chassis_w := float(ghost.get("chassis_width_in", ref_w_default))
	if not is_finite(ref_chassis_w) or ref_chassis_w <= 0.0:
		ref_chassis_w = ref_w_default

	var cur_world := str(current.get("world_id", ""))
	var cur_seed_present := current.has("seed")
	var cur_seed := int(current.get("seed", ref_seed))
	var cur_obs := str(current.get("obstacle_preset", ""))
	var cur_chassis := str(current.get("chassis_id", ""))
	var cur_ctrl := str(current.get("controller_mode", ""))

	var world_mismatch := (not ref_world.is_empty()) and (not cur_world.is_empty()) and (ref_world != cur_world)
	var seed_mismatch := cur_seed_present and ghost.has("seed") and (cur_seed != ref_seed)
	var obstacle_mismatch := (not ref_obs.is_empty()) and (not cur_obs.is_empty()) and (ref_obs != cur_obs)
	var chassis_mismatch := (not ref_chassis.is_empty()) and (not cur_chassis.is_empty()) and (ref_chassis != cur_chassis)
	var mismatch_reasons: Array[String] = []
	if world_mismatch:
		mismatch_reasons.append("world")
	if seed_mismatch:
		mismatch_reasons.append("seed")
	if obstacle_mismatch:
		mismatch_reasons.append("obstacles")
	var scenario_mismatch := not mismatch_reasons.is_empty()

	return {
		"pinned": true,
		"visible": visible_flag,
		"label": str(ghost.get("label", "")),
		"source": str(ghost.get("source", "live")),
		"cur_phase": cur_phase,
		"ref_phase": str(ghost.get("final_phase", "")),
		"cur_score_total": cur_score,
		"ref_score_total": ref_score,
		"score_delta": cur_score - ref_score,
		"split_ref_score": int(matched.get("score_total", ref_score)),
		"split_score_delta": cur_score - int(matched.get("score_total", ref_score)),
		"cur_time_s": snappedf(cur_t, 0.01),
		"ref_time_s": snappedf(ref_dur, 0.01),
		"time_delta_s": snappedf(cur_t - ref_dur, 0.01),
		"cur_min_wall_in": snappedf(cur_min_wall, 0.001) if cur_min_wall >= 0.0 else -1.0,
		"ref_min_wall_in": snappedf(ref_min_wall, 0.001) if ref_min_wall >= 0.0 else -1.0,
		"has_wall_clearance_delta": has_wall_delta,
		"min_wall_delta_in": wall_delta,
		"cur_min_veh_in": snappedf(cur_min_veh, 0.001) if cur_min_veh >= 0.0 else -1.0,
		"ref_min_veh_in": snappedf(ref_min_veh, 0.001) if ref_min_veh >= 0.0 else -1.0,
		"has_veh_clearance_delta": has_veh_delta,
		"min_veh_delta_in": veh_delta,
		"cur_wall_contacts": cur_wall_c,
		"ref_wall_contacts": ref_wall_c,
		"wall_contacts_delta": cur_wall_c - ref_wall_c,
		"cur_veh_contacts": cur_veh_c,
		"ref_veh_contacts": ref_veh_c,
		"veh_contacts_delta": cur_veh_c - ref_veh_c,
		"cur_total_contacts": cur_total_c,
		"ref_total_contacts": ref_total_c,
		"contact_count_delta": cur_total_c - ref_total_c,
		"ghost_pose_in": [snappedf(ghost_pose.x, 0.01), snappedf(ghost_pose.y, 0.01), snappedf(ghost_pose.z, 0.001)],
		"spatial_gap_in": snappedf(spatial_gap, 0.02),
		"trail_point_count": trail_pts.size(),
		"ref_chassis_width_in": snappedf(ref_chassis_w, 0.01),
		"world_mismatch": world_mismatch,
		"seed_mismatch": seed_mismatch,
		"obstacle_mismatch": obstacle_mismatch,
		"chassis_mismatch": chassis_mismatch,
		"scenario_mismatch": scenario_mismatch,
		"mismatch_reasons": mismatch_reasons,
		"cur_meta": {
			"world_id": cur_world,
			"seed": cur_seed,
			"controller_mode": cur_ctrl,
			"chassis_id": cur_chassis,
			"obstacle_preset": cur_obs,
		},
		"ref_meta": {
			"world_id": ref_world,
			"seed": ref_seed,
			"controller_mode": str(ghost.get("controller_mode", "")),
			"chassis_id": ref_chassis,
			"chassis_width_in": snappedf(ref_chassis_w, 0.01),
			"obstacle_preset": ref_obs,
			"hardware_noise_profile": str(ghost.get("hardware_noise_profile", "nominal")),
			"frame_count": int(ghost.get("frame_count", 0)),
		},
	}
