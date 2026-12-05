extends SceneTree

# Headless live-physics (Jolt 120 Hz) full-match sweep runner.
# Usage (from repository root):
#   GODOT_BIN="$(bash arena_sim/tools/install_godot.sh --print-bin)"
#   "$GODOT_BIN" --headless --fixed-fps 120 --path ./arena_sim/project \
#     --script "$(pwd)/arena_sim/tools/live_mission_sweep.gd" -- --seed=100 --world=world-ccw-line-sq-adv-align

const DRIVE_PHASES: Array[String] = ["ENTER", "LAP", "TO_PIT", "EXIT_PIT", "PARK"]

var _main: Node = null
var _frames: int = 0
var _seed: int = 100
var _world_id: String = "world-ccw-line-sq-adv-align"
var _controller_mode: String = ""
var _chassis_id: String = ""
var _mechanism_id: String = ""
var _obstacle_preset: String = ""
var _policy_path: String = ""

var _has_prev_sample: bool = false
var _last_sample_pos: Vector2 = Vector2.ZERO
var _cur_still_s: float = 0.0
var _longest_still_s: float = 0.0


func _initialize() -> void:
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--seed="):
			_seed = int(arg.substr(7))
		elif arg.begins_with("--world="):
			_world_id = arg.substr(8).strip_edges()
		elif arg.begins_with("--mode="):
			_controller_mode = arg.substr(7).strip_edges()
		elif arg.begins_with("--chassis="):
			_chassis_id = arg.substr(10).strip_edges()
		elif arg.begins_with("--mechanism="):
			_mechanism_id = arg.substr(12).strip_edges()
		elif arg.begins_with("--obstacle-preset="):
			_obstacle_preset = arg.substr(18).strip_edges()
		elif arg.begins_with("--policy="):
			_policy_path = arg.substr(9).strip_edges()
	var packed := ResourceLoader.load("res://scenes/main.tscn") as PackedScene
	if packed == null:
		printerr("ERROR: failed to load res://scenes/main.tscn")
		quit(1)
		return
	_main = packed.instantiate()
	root.add_child(_main)


func _physics_process(_delta: float) -> bool:
	if _main == null:
		return false
	_frames += 1
	if _frames == 2:
		var res: Dictionary = _main.set_world(_world_id, _seed, "", -1.0, _obstacle_preset)
		if not bool(res.get("ok", false)):
			printerr("ERROR: set_world(%s, %d) failed: %s" % [_world_id, _seed, str(res.get("error", ""))])
			_cleanup_and_quit(1)
			return false
		if not _policy_path.is_empty():
			var ptxt := FileAccess.get_file_as_string(_policy_path)
			var pres_rl: Dictionary = _main.import_rl_policy_json(ptxt)
			if not bool(pres_rl.get("ok", false)):
				printerr("ERROR: import_rl_policy_json(%s) failed: %s" % [_policy_path, str(pres_rl.get("error", ""))])
				_cleanup_and_quit(1)
				return false
		elif not _controller_mode.is_empty():
			var mres: Dictionary = _main.set_controller(_controller_mode)
			if not bool(mres.get("ok", false)):
				printerr("ERROR: set_controller(%s) failed: %s" % [_controller_mode, str(mres.get("error", ""))])
				_cleanup_and_quit(1)
				return false
		var patch := {}
		if not _chassis_id.is_empty():
			patch["chassis_id"] = _chassis_id
		if not _mechanism_id.is_empty():
			patch["mechanism_id"] = _mechanism_id
		if not patch.is_empty():
			var pres: Dictionary = _main.apply_robot_patch(patch)
			if not bool(pres.get("ok", false)):
				printerr("ERROR: apply_robot_patch(%s) failed: %s" % [str(patch), str(pres.get("error", ""))])
				_cleanup_and_quit(1)
				return false
		_has_prev_sample = false
		_cur_still_s = 0.0
		_longest_still_s = 0.0
		return false
	if _frames < 3:
		return false

	var m = _main._mission
	var snap: Dictionary = _main.robot_rig.get_state_snapshot()
	var pose: Vector3 = snap.get("pose_in", Vector3.ZERO)

	if _frames % 120 == 0:
		var pos := Vector2(pose.x, pose.y)
		if m._phase in DRIVE_PHASES:
			if _has_prev_sample:
				if pos.distance_to(_last_sample_pos) < 1.0:
					_cur_still_s += 1.0
					if _cur_still_s > _longest_still_s:
						_longest_still_s = _cur_still_s
				else:
					_cur_still_s = 0.0
			_last_sample_pos = pos
			_has_prev_sample = true
		else:
			_cur_still_s = 0.0
			_has_prev_sample = false

	if m._phase in ["DONE", "STOPPED"] or _main._sim_time_s >= 185.0:
		var sc: Dictionary = m.compute_score()
		print(
			"RESULT seed=%d t=%.1f phase=%s stop=%s laps=%d exch=%s parked=%s recoveries=%d longest_still_s=%.1f lv=%d pts=%d/390 wc=%s vc=%s preset=%s"
			% [
				_seed,
				float(_main._sim_time_s),
				str(m._phase),
				str(m._stop_reason),
				int(m._laps),
				str(m._exchange_result),
				str(m._parked),
				int(m._stall_recoveries),
				_longest_still_s,
				int(m._line_violations),
				int(sc.get("total_pts", 0)),
				str(sc.get("wall_contacts", [])),
				str(sc.get("vehicle_contacts", [])),
				str(_main._world.obstacle_preset if _main._world != null else ""),
			]
		)
		_cleanup_and_quit(0)
	return false


func _cleanup_and_quit(code: int) -> void:
	if _main != null and is_instance_valid(_main):
		if _main.get_parent() != null:
			_main.get_parent().remove_child(_main)
		_main.free()
		_main = null
	quit(code)
