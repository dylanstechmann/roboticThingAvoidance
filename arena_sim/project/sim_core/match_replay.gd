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
	vehicle_contact: bool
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
	_frames.append({
		"time_s": sim_time_s,
		"pose_in": pose_in,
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


func get_duration_s() -> float:
	if _frames.is_empty():
		return 0.0
	return float(_frames[_frames.size() - 1].get("time_s", 0.0))


func get_contact_events() -> Array[Dictionary]:
	return _contact_events.duplicate(true)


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
		var wa: Vector2 = fr.get("wheel_angles", Vector2.ZERO) as Vector2
		var px_arr: Array = []
		for pxf in (fr.get("plush_xfs", []) as Array):
			if pxf is Transform3D:
				px_arr.append(_xf_to_arr(pxf as Transform3D))
		out_frames.append({
			"time_s": snappedf(float(fr.get("time_s", 0.0)), 0.001),
			"pose_in": [snappedf(p.x, 0.001), snappedf(p.y, 0.001), snappedf(p.z, 0.0001)],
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
