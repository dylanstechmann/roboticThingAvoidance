extends RefCounted

# A mission log is one header, then one record per 50 ms control step (schemas/mission-log-v1.json).
# The logs here come from a robot that drives a known straight line, so the right replay is known.

const DT_S := 0.05
const COUNTS := 90
const STEP_IN := COUNTS * TAU * EkfEstimator.DEFAULT_WHEEL_RADIUS_IN / EkfEstimator.DEFAULT_COUNTS_PER_REV
# Above the track and facing it: 44 steps cross both white bands and end 5 in from the wall.
const START := Vector3(48.0, 40.0, -PI / 2.0)
const STEPS := 44
const WRONG_START_IN := 0.8


func run(t: TestHarness) -> void:
	_test_missing_records_are_refused(t)
	_test_board_log_phases_and_laps(t)
	_test_early_crossing_is_not_a_lap(t)
	_test_late_steps(t)
	_test_a_board_log_starts_at_zero(t)
	_test_the_first_record_counts(t)
	_test_sensing_modes(t)


func _record(seq: int, over: Dictionary = {}) -> Dictionary:
	var rec := {
		"v": 1, "seq": seq, "t_s": snappedf(seq * DT_S, 0.0001), "enc": [COUNTS, COUNTS], "gyro": 0.0,
		"white": [false, false, false, false, false, false, false, false], "changes": [],
		"tof": [null, null, null, null], "obs": {}, "state": "LAP", "pose": null,
	}
	rec.merge(over, true)
	return rec


func _header(over: Dictionary = {}) -> Dictionary:
	var hdr := {
		"v": 1, "log": "mission", "start_pose": [START.x, START.y, START.z], "dt_s": DT_S, "preset": "mission_v2",
		"lap_length_m": 4.0, "stop_at_s": 178.0, "sensing": "full",
	}
	hdr.merge(over, true)
	return hdr


func _import(mr: MatchReplay, rows: Array, world: RulesetWorld = null) -> Dictionary:
	return mr.import_mission_log_jsonl("\n".join(rows.map(func(row: Dictionary) -> String: return JSON.stringify(row))), null, world)


func _test_missing_records_are_refused(t: TestHarness) -> void:
	var mr := MatchReplay.new()
	var rows: Array = [_header()]
	for seq in range(8):
		rows.append(_record(seq))
	t.assert_true(bool(_import(mr, rows).get("ok", false)), "a complete log imports")

	var no_start := rows.duplicate()
	no_start.remove_at(1)
	no_start.remove_at(1)
	var res := _import(mr, no_start)
	t.assert_false(bool(res.get("ok", true)), "a log without its first records is refused")
	t.assert_contains(str(res.get("error", "")), "first 2 records are missing", "the message says what is missing")

	var gap := rows.duplicate()
	gap.remove_at(5)
	res = _import(mr, gap)
	t.assert_false(bool(res.get("ok", true)), "a log with a gap is refused")
	t.assert_contains(str(res.get("error", "")), "Expected record 4 on line 6 but found 5", "the message says where the gap is")

	var no_numbers := rows.duplicate(true)
	(no_numbers[1] as Dictionary).erase("seq")
	t.assert_false(bool(_import(mr, no_numbers).get("ok", true)), "a log without record numbers is refused")
	for bad_dt in [0.0, -0.05]:
		var bad_header := rows.duplicate()
		bad_header[0] = _header({"dt_s": bad_dt})
		t.assert_false(bool(_import(mr, bad_header).get("ok", true)), "a step of %s s is refused" % bad_dt)
	t.assert_eq(mr.get_frame_count(), 8, "a refused log leaves the loaded replay alone")


## [state after the step, laps after the step, what the supervisor received, distance driven in m]
func _import_mission(t: TestHarness, header: Dictionary, steps: Array) -> Dictionary:
	var mr := MatchReplay.new()
	var rows: Array = [header]
	for i in range(steps.size()):
		var obs: Dictionary = (steps[i][2] as Dictionary).duplicate()
		obs["odometry_m"] = steps[i][3]
		rows.append(_record(i, {"state": steps[i][0], "obs": obs}))
	var res := _import(mr, rows)
	t.assert_true(bool(res.get("ok", false)), "the log imports: %s" % res.get("error", ""))
	res["score"] = mr.get_frame(mr.get_frame_count() - 1).get("score_total", -1)
	for i in range(mr.get_frame_count()):
		var frame := mr.get_frame(i)
		t.assert_eq(str(frame.get("phase", "")), str(steps[i][0]), "record %d keeps its logged phase" % i)
		t.assert_eq(int(frame.get("laps", -1)), int(steps[i][1]), "laps after record %d" % i)
	return res


func _test_board_log_phases_and_laps(t: TestHarness) -> void:
	# The board times the exchange itself, so no observation says when EXCHANGE ends.
	var crossing := {"checker_crossing": true}
	var res := _import_mission(t, _header(), [
		["WAIT_START", 0, {}, 0.0],
		["ENTER", 0, {"start_signal": true}, 0.0],
		["LAP", 0, crossing, 0.5],
		["LAP", 1, crossing, 4.5],
		["LAP", 1, {}, 5.0],
		["TO_PIT", 2, crossing, 8.5],
		["EXCHANGE", 2, {"at_pit_box": true}, 9.5],
		["EXCHANGE", 2, {}, 9.5],
		["EXIT_PIT", 2, {}, 9.5],
		["LAP", 2, crossing, 10.5],
		["LAP", 2, crossing, 11.0],
		["PARK", 3, crossing, 14.5],
		["DONE", 3, {"in_assigned_box": true}, 15.0],
	])
	t.assert_eq(str(res.get("final_phase", "")), "DONE", "the replay ends where the robot ended")
	t.assert_eq(int(res.get("laps", 0)), 3, "the replay counts the robot's laps")
	t.assert_eq(int(res["score"]), 3 * 50 + 15 + 10, "laps, parking and the flag start score")

	res = _import_mission(t, _header(), [
		["WAIT_START", 0, {}, 0.0],
		["ENTER", 0, {"start_signal": true}, 0.0],
		["STOPPED", 0, {}, 0.4],
	])
	t.assert_eq(str(res.get("final_phase", "")), "STOPPED", "a stop that no observation explains is replayed")
	res = _import_mission(t, _header({"preset": "aggressive"}), [["WAIT_START", 0, {}, 0.0], ["SWITCH_HOLD", 0, {}, 0.0], ["ENTER", 0, {}, 0.0]])
	t.assert_eq(int(res["score"]), 0, "a start by switch does not score as a flag start")


func _test_early_crossing_is_not_a_lap(t: TestHarness) -> void:
	var crossing := {"checker_crossing": true}
	# The board needs 0.85 * 4.0 * 0.5 = 1.7 m between crossings, the simulator 3.4 m.
	_import_mission(t, _header(), [
		["ENTER", 0, {}, 0.0], ["LAP", 0, crossing, 1.0], ["LAP", 0, crossing, 2.6], ["LAP", 1, crossing, 2.8],
		["LAP", 1, crossing, 4.4],
	])
	_import_mission(t, _header({"preset": "aggressive"}), [
		["ENTER", 0, {}, 0.0], ["LAP", 0, crossing, 1.0], ["LAP", 0, crossing, 4.3], ["LAP", 1, crossing, 4.5],
	])


func _test_late_steps(t: TestHarness) -> void:
	# The third step starts 50 ms late. The board's estimator still adds one 50 ms step, and the simulator the real time.
	for spec in [["mission_v2", DT_S, 0.2], ["mission_v2", 0.1, 0.4], ["aggressive", DT_S, 0.25], ["aggressive", 0.1, 0.3]]:
		var rows: Array = [_header({"preset": spec[0], "dt_s": spec[1], "sensing": "odometry_only", "start_pose": [48.0, 24.0, 0.0]})]
		var times := [0.0, 0.05, 0.15, 0.2]
		for i in range(times.size()):
			rows.append(_record(i, {"t_s": times[i], "gyro": 1.0}))
		var res := _import(MatchReplay.new(), rows)
		var heading := float((res.get("final_pose_in", [0.0, 0.0, 0.0]) as Array)[2])
		t.assert_near(heading, spec[2], 0.002, "heading after a late step, preset %s, dt_s %s" % [spec[0], spec[1]])


func _test_a_board_log_starts_at_zero(t: TestHarness) -> void:
	# The board's clock runs since it was switched on, here 35 s before the log starts. The simulator's starts with the match.
	for spec in [["mission_v2", 35.2, 0.0], ["aggressive", 0.05, 0.05]]:
		var rows: Array = [_header({"preset": spec[0]})]
		for i in range(5):
			rows.append(_record(i, {"t_s": spec[1] + i * DT_S}))
		var mr := MatchReplay.new()
		t.assert_true(bool(_import(mr, rows).get("ok", false)), "the log imports")
		t.assert_near(float(mr.get_frame(0).get("time_s", -1.0)), spec[2], 1e-6, "first frame, preset %s" % spec[0])
		t.assert_near(mr.get_duration_s(), spec[2] + 4 * DT_S, 1e-6, "last frame, preset %s" % spec[0])


func _test_the_first_record_counts(t: TestHarness) -> void:
	var rows: Array = [_header({"sensing": "odometry_only"}), _record(0), _record(1, {"enc": [0, 0]})]
	t.assert_near(_end_y(rows, null), START.y - STEP_IN, 0.006, "the first record's encoder counts move the robot")

	# Standing still, a wrong gyro reading is bias. Each still record makes the robot surer of it, the first one too.
	var headings: Array[float] = []
	for still_records in [1, 2]:
		rows = [_header({"sensing": "odometry_only", "start_pose": [48.0, 24.0, 0.0]})]
		for i in range(still_records + 100):
			rows.append(_record(i, {"enc": [0, 0] if i < still_records else [COUNTS, COUNTS], "gyro": 0.02}))
		headings.append(float((_import(MatchReplay.new(), rows).get("final_pose_in", [0.0, 0.0, 9.0]) as Array)[2]))
	# Bias sd and gyro noise are both 0.02 rad/s, so 1 record explains 1/2 of the reading and 2 records 2/3 of it.
	t.assert_near(headings[0], 100 * DT_S * 0.02 / 2.0, 0.003, "one still record")
	t.assert_near(headings[1], 100 * DT_S * 0.02 / 3.0, 0.003, "two still records")


## The straight drive as its sensors saw it. The logged start pose is WRONG_START_IN too far back.
func _straight_drive(sensing: String, world: RulesetWorld) -> Array:
	var rings := SensorSuite.band_rings_from_catalog(null)
	var slabs := world.get_nominal_barrier_slabs()
	var rows: Array = [_header({"sensing": sensing, "start_pose": [START.x, START.y + WRONG_START_IN, START.z]})]
	var before := SensorSuite.reflectance_read(START, rings["outer"], rings["inner"])
	for i in range(STEPS + 1):
		var pose := START + Vector3(0.0, -STEP_IN * i, 0.0)
		var white := SensorSuite.reflectance_read(pose, rings["outer"], rings["inner"])
		var ranges: Array = []
		for ray in SensorSuite.get_ekf_wall_rays():
			var at := Vector2(pose.x, pose.y) + Vector2(ray["forward_in"], ray["lateral_in"]).rotated(pose.z)
			var way := Vector2.from_angle(pose.z + float(ray["angle_rad"]))
			var range_in := SensorSuite.ray_cast_barrier_slabs(at.x, at.y, way.x, way.y, slabs["aabbs"], slabs["segs"], SensorSuite.MAX_RANGE_IN)
			ranges.append(null if range_in < 0.0 else range_in)
		rows.append(_record(i, {
			"enc": [0, 0] if i == 0 else [COUNTS, COUNTS],
			"white": white,
			"changes": range(8).filter(func(k: int) -> bool: return white[k] != before[k]),
			"tof": ranges,
		}))
		before = white
	return rows


func _end_y(rows: Array, world: RulesetWorld) -> float:
	return float((_import(MatchReplay.new(), rows, world).get("final_pose_in", [0.0, -99.0, 0.0]) as Array)[1])


func _test_sensing_modes(t: TestHarness) -> void:
	var world := RulesetWorld.build(ArenaCatalog.load_default(), "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var true_y := START.y - STEP_IN * STEPS
	var y := {}
	for sensing in ["odometry_only", "lines_only", "ranges_only", "full"]:
		y[sensing] = _end_y(_straight_drive(sensing, world), world)
	t.assert_near(y["odometry_only"], true_y + WRONG_START_IN, 0.011, "odometry alone keeps the wrong start")
	t.assert_near(y["lines_only"], true_y, 0.5 * WRONG_START_IN, "line crossings correct the wrong start")
	t.assert_near(y["ranges_only"], true_y, 0.5 * WRONG_START_IN, "ranges correct the wrong start")
	t.assert_near(y["full"], true_y, 0.5 * WRONG_START_IN, "both correct the wrong start")

	# A log that names one kind of sensor must not use the readings of the other kind.
	t.assert_eq(_end_y(_straight_drive("lines_only", world), null), y["lines_only"], "lines_only ignores the ranges")
	var no_lines := _straight_drive("ranges_only", world)
	var no_ranges := _straight_drive("full", world)
	var old_form := _straight_drive("lines_only", world)
	var no_changes := _straight_drive("lines_only", world)
	var crossings := 0
	for i in range(1, no_lines.size()):
		no_lines[i]["changes"] = []
		no_lines[i]["white"] = _record(0)["white"]
		no_ranges[i]["tof"] = [null, null, null, null]
		old_form[i]["changes"] = (old_form[i]["changes"] as Array).map(func(k: int) -> Array: return [k, old_form[i]["white"][k]])
		crossings += (no_changes[i]["changes"] as Array).size()
		no_changes[i]["changes"] = []
	t.assert_gt(crossings, 8, "the drive crosses the bands")
	t.assert_eq(_end_y(no_lines, world), y["ranges_only"], "ranges_only ignores the lines")
	t.assert_eq(_end_y(no_ranges, world), y["lines_only"], "a full log uses its line crossings")
	t.assert_ne(y["full"], y["ranges_only"], "a full log uses more than its ranges")
	t.assert_ne(y["full"], y["lines_only"], "a full log uses more than its line crossings")
	t.assert_eq(_end_y(old_form, world), y["lines_only"], "the older [sensor, is_white] form gives the same replay")
	t.assert_eq(_end_y(no_changes, world), y["lines_only"], "crossings are found in `white` when `changes` is empty")
