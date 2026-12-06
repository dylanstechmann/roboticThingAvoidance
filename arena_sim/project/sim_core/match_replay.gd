class_name MatchReplay
extends RefCounted

## Compact 20 Hz match keyframe recorder for interactive timeline scrubbing
## and gray-wall / plush contact event jumping without mutating live Jolt physics.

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
