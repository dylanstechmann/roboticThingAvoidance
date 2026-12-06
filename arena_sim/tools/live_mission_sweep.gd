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
var _divider_variant: String = ""
var _wall_thickness_in: float = -1.0
var _controller_mode: String = ""
var _chassis_id: String = ""
var _mechanism_id: String = ""
var _motor_id: String = ""
var _wheel_id: String = ""
var _sensor_suite_id: String = ""
var _track_mm: float = -1.0
var _obstacle_preset: String = ""
var _policy_path: String = ""
var _noise_profile: String = ""
var _trace_contacts: bool = false
var _trace_exchange: bool = false
var _prev_exch_sub: String = ""
var _prev_exch_phase: String = ""
var _prev_blue_revoked: bool = false

var _has_prev_sample: bool = false
var _last_sample_pos: Vector2 = Vector2.ZERO
var _cur_still_s: float = 0.0
var _longest_still_s: float = 0.0
var _prev_wall_contact: bool = false
var _prev_vehicle_contact: bool = false


func _initialize() -> void:
	for arg in OS.get_cmdline_user_args():
		if arg.begins_with("--seed="):
			_seed = int(arg.substr(7))
		elif arg.begins_with("--world="):
			_world_id = arg.substr(8).strip_edges()
		elif arg.begins_with("--divider="):
			_divider_variant = arg.substr(10).strip_edges()
		elif arg.begins_with("--wall-in="):
			_wall_thickness_in = float(arg.substr(10))
		elif arg.begins_with("--mode="):
			_controller_mode = arg.substr(7).strip_edges()
		elif arg.begins_with("--chassis="):
			_chassis_id = arg.substr(10).strip_edges()
		elif arg.begins_with("--mechanism="):
			_mechanism_id = arg.substr(12).strip_edges()
		elif arg.begins_with("--motor="):
			_motor_id = arg.substr(8).strip_edges()
		elif arg.begins_with("--wheel="):
			_wheel_id = arg.substr(8).strip_edges()
		elif arg.begins_with("--sensor-suite="):
			_sensor_suite_id = arg.substr(15).strip_edges()
		elif arg.begins_with("--track-mm="):
			_track_mm = float(arg.substr(11))
		elif arg.begins_with("--obstacle-preset="):
			_obstacle_preset = arg.substr(18).strip_edges()
		elif arg.begins_with("--policy="):
			_policy_path = arg.substr(9).strip_edges()
		elif arg.begins_with("--noise-profile="):
			_noise_profile = arg.substr(16).strip_edges()
		elif arg == "--trace-contacts":
			_trace_contacts = true
		elif arg == "--trace-exchange":
			_trace_exchange = true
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
		var res: Dictionary = _main.set_world(_world_id, _seed, _divider_variant, _wall_thickness_in, _obstacle_preset)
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
		if not _motor_id.is_empty():
			patch["motor_id"] = _motor_id
		if not _wheel_id.is_empty():
			patch["wheel_id"] = _wheel_id
		if not _sensor_suite_id.is_empty():
			patch["sensor_suite_id"] = _sensor_suite_id
		if _track_mm > 0.0:
			patch["track_mm"] = _track_mm
		if not patch.is_empty():
			var pres: Dictionary = _main.apply_robot_patch(patch)
			if not bool(pres.get("ok", false)):
				printerr("ERROR: apply_robot_patch(%s) failed: %s" % [str(patch), str(pres.get("error", ""))])
				_cleanup_and_quit(1)
				return false
		if not _noise_profile.is_empty():
			var nres: Dictionary = _main.set_hardware_noise_profile(_noise_profile)
			if not bool(nres.get("ok", false)):
				printerr("ERROR: set_hardware_noise_profile(%s) failed: %s" % [_noise_profile, str(nres.get("error", ""))])
				_cleanup_and_quit(1)
				return false
		_has_prev_sample = false
		_cur_still_s = 0.0
		_longest_still_s = 0.0
		_prev_wall_contact = false
		_prev_vehicle_contact = false
		return false
	if _frames < 3:
		return false

	var m = _main._mission
	var snap: Dictionary = _main.robot_rig.get_state_snapshot()
	var pose: Vector3 = snap.get("pose_in", Vector3.ZERO)

	if _trace_contacts:
		var cur_wc := bool(snap.get("wall_contact", false))
		var cur_vc := bool(snap.get("vehicle_contact", false))
		if cur_wc and not _prev_wall_contact:
			print(
				"HOTSPOT seed=%d kind=wall t=%.2f lap=%d phase=%s x=%.2f y=%.2f yaw_deg=%.1f"
				% [_seed, float(_main._sim_time_s), int(m._laps), str(m._phase), pose.x, pose.y, rad_to_deg(pose.z)]
			)
		if cur_vc and not _prev_vehicle_contact:
			print(
				"HOTSPOT seed=%d kind=vehicle t=%.2f lap=%d phase=%s x=%.2f y=%.2f yaw_deg=%.1f"
				% [_seed, float(_main._sim_time_s), int(m._laps), str(m._phase), pose.x, pose.y, rad_to_deg(pose.z)]
			)
		_prev_wall_contact = cur_wc
		_prev_vehicle_contact = cur_vc

	if _trace_exchange:
		var cur_sub := str(m._exchange_subphase)
		var cur_phase := str(m._phase)
		var cur_rev := bool(m._blue_revoked)
		if cur_phase == "EXCHANGE" and (cur_sub != _prev_exch_sub or _frames % 12 == 0):
			var bt: Vector2 = snap.get("blue_tire_pos_in", Vector2.ZERO)
			var rt: Vector2 = snap.get("red_tire_pos_in", Vector2.ZERO)
			var lb := SensorSuite.to_local(pose, bt)
			var b_cols: Array[String] = []
			var bt_node: RigidBody3D = _main.arena_builder.get_blue_tire() if _main.arena_builder != null else null
			if bt_node != null and is_instance_valid(bt_node):
				for cb in bt_node.get_colliding_bodies():
					if is_instance_valid(cb):
						b_cols.append(cb.name)
			print(
				"EXCH seed=%d t=%.2f sub=%s pose=(%.2f,%.2f,%.1fdeg) bt=(%.2f,%.2f,h=%.3f) rt=(%.2f,%.2f) lb=(%.2f,%.2f) lift=%.3f gate=%.2f in=%s car=%s bcol=%s"
				% [
					_seed,
					float(_main._sim_time_s),
					cur_sub,
					pose.x,
					pose.y,
					rad_to_deg(pose.z),
					bt.x,
					bt.y,
					float(snap.get("blue_tire_height_m", 0.0)),
					rt.x,
					rt.y,
					lb.x,
					lb.y,
					float(snap.get("lift_height_m", 0.0)),
					float(snap.get("gate_open", 0.0)),
					str(bool(snap.get("blue_tire_in_intake", false))),
					str(bool(snap.get("blue_tire_carried", false))),
					str(b_cols),
				]
			)
		if cur_rev and not _prev_blue_revoked:
			print(
				"BLUE_REVOKED seed=%d t=%.2f phase=%s pose=(%.2f,%.2f,%.1fdeg) b_h=%.3f b_c=%s"
				% [
					_seed,
					float(_main._sim_time_s),
					cur_phase,
					pose.x,
					pose.y,
					rad_to_deg(pose.z),
					float(snap.get("blue_tire_height_m", 0.0)),
					str(bool(snap.get("blue_tire_contact", false))),
				]
			)
		_prev_exch_sub = cur_sub
		_prev_exch_phase = cur_phase
		_prev_blue_revoked = cur_rev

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
		var park_ov_pct := int(roundf(float(sc.get("park_overlap_frac", 0.0)) * 100.0))
		print(
			"RESULT seed=%d t=%.1f phase=%s stop=%s laps=%d exch=%s parked=%s park_ov=%d%% recoveries=%d longest_still_s=%.1f lv=%d pts=%d/390 wc=%s vc=%s preset=%s"
			% [
				_seed,
				float(_main._sim_time_s),
				str(m._phase),
				str(m._stop_reason),
				int(m._laps),
				str(m._exchange_result),
				str(m._parked),
				park_ov_pct,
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
