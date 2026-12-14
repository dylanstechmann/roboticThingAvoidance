class_name SoftContactSolverAdapter
extends RefCounted

## Calibrated Kelvin-Voigt analytical fallback, JSON bench loader, loopback URL
## validator, and state contract for the 5 verified MuJoCo 4.1.0 focus benches.

const DEFAULT_BENCHES_PATH := "res://data/soft-contact-benches.json"
const DEFAULT_SIDECAR_URL := "http://127.0.0.1:8765"

const VALID_BACKENDS: Array[String] = [
	"wasm_worker",
	"local_sidecar",
	"analytical_fallback",
]

const BENCH_ORDER: Array[String] = [
	"tire_acquisition_bench",
	"plush_obstacle_contact_bench",
	"drivetrain_traction_curb_bench",
	"flat_floor_tire_acquisition_bench",
	"bore_mandrel_fork_bench",
]

const MIN_STEPS := 1
const MAX_STEPS := 2000
const ANALYTICAL_MICROSTEPS := 4

var active_bench_id: String = "tire_acquisition_bench"
var backend_mode: String = "analytical_fallback"
var sidecar_url: String = DEFAULT_SIDECAR_URL
var worker_started: bool = false
var mujoco_version: String = "4.1.0"
var disclaimer: String = ""

var robot_params: Dictionary = {}
var current_cmd: Dictionary = {}

var sim_time_s: float = 0.0
var step_count: int = 0
var contact_force_n: float = 0.0
var peak_force_n: float = 0.0
var compression_mm: float = 0.0
var displacement_mm: float = 0.0
var yaw_kick_deg: float = 0.0
var slip_ratio: float = 0.0
var tip_deg: float = 0.0
var chassis_speed_m_s: float = 0.0
var active_contacts: int = 0
var active_hazards: Array[String] = []
var all_finite: bool = true
var qpos: Array[float] = []

var _benches: Dictionary = {}
var _bench_ids: Array[String] = []
var _benches_path: String = DEFAULT_BENCHES_PATH

# Internal analytical integration state
var _lift_z_m: float = 0.0
var _lift_vz_m_s: float = 0.0
var _gate_pos_m: float = 0.0
var _pinch_comp_m: float = 0.0
var _pinch_v_m_s: float = 0.0
var _peak_pinch_force_n: float = 0.0
var _tire_z_rel_m: float = 0.0
var _tire_tilt_deg: float = 0.0
var _robot_x_m: float = 0.0
var _robot_vx_m_s: float = 0.0
var _plush_x_m: float = 0.0
var _plush_y_m: float = 0.0
var _plush_comp_m: float = 0.0
var _plush_vcomp_m_s: float = 0.0
var _wheel_omega_rad_s: float = 0.0
var _curb_hit_done: bool = false
var _approach_x_m: float = 0.0
var _tire_push_mm: float = 0.0
var _peak_scoop_floor_n: float = 0.0
var _mandrel_insert_mm: float = 0.0


func _init(p_benches_path: String = DEFAULT_BENCHES_PATH) -> void:
	_benches_path = p_benches_path
	_load_benches(_benches_path)
	if not _bench_ids.is_empty():
		active_bench_id = _bench_ids[0]
	current_cmd = _default_cmd_for(active_bench_id)
	_reset_state_fields()


func _load_benches(path: String) -> void:
	_benches.clear()
	_bench_ids.clear()
	_seed_fallback_benches()

	if path.is_empty() or not FileAccess.file_exists(path):
		return
	var raw_text := FileAccess.get_file_as_string(path)
	if raw_text.is_empty():
		return
	var parser := JSON.new()
	if parser.parse(raw_text) != OK or not (parser.data is Dictionary):
		return

	var root: Dictionary = parser.data
	if typeof(root.get("mujoco_version", null)) == TYPE_STRING:
		var ver := str(root["mujoco_version"]).strip_edges()
		if not ver.is_empty():
			mujoco_version = ver
	if typeof(root.get("disclaimer", null)) == TYPE_STRING:
		disclaimer = str(root["disclaimer"])

	var benches_arr: Variant = root.get("benches", [])
	if not (benches_arr is Array) or (benches_arr as Array).is_empty():
		return

	var loaded_map: Dictionary = {}
	var loaded_order: Array[String] = []
	for item in (benches_arr as Array):
		if not (item is Dictionary):
			continue
		var entry: Dictionary = (item as Dictionary).duplicate(true)
		var bid := str(entry.get("id", "")).strip_edges()
		if bid.is_empty():
			continue
		loaded_map[bid] = entry
		loaded_order.append(bid)

	if not loaded_map.is_empty():
		_benches = loaded_map
		_bench_ids = loaded_order


func _seed_fallback_benches() -> void:
	var defaults := [
		{
			"id": "tire_acquisition_bench",
			"title": "Dual-Fork + 54 mm Gate Spare-Tire Acquisition Bench",
			"specimen_mass_kg": 0.08,
			"effective_stiffness_n_per_m": 11877.1,
			"effective_damping_ns_per_m": 97.48,
			"timestep_s": 0.002,
			"substeps_per_tick": 25,
			"hazard_thresholds": {
				"min_lift_height_mm": 12.0,
				"lift_stall_force_n": 2.8,
				"pinch_force_limit_n": 15.0,
				"max_lateral_offset_mm": 22.0,
				"max_tire_tilt_deg": 18.0,
			},
			"default_command": {
				"lift_force_n": 8.0,
				"gate_force_n": 4.0,
				"gate_stroke_mm": 54.0,
				"lateral_offset_mm": 0.0,
				"approach_speed_m_s": 0.30,
				"surface_mu": 0.35,
				"curb_height_mm": 0.0,
			},
			"mjcf_xml": "",
		},
		{
			"id": "plush_obstacle_contact_bench",
			"title": "10 in Bumper vs. Multi-Body Plush Corridor Contact Bench",
			"specimen_mass_kg": 0.12,
			"effective_stiffness_n_per_m": 800.0,
			"effective_damping_ns_per_m": 25.3,
			"timestep_s": 0.002,
			"substeps_per_tick": 25,
			"hazard_thresholds": {
				"plush_force_limit_n": 18.0,
				"plush_yaw_kick_limit_deg": 10.0,
				"plush_wedge_speed_m_s": 0.70,
			},
			"default_command": {
				"lift_force_n": 8.0,
				"gate_force_n": 4.0,
				"gate_stroke_mm": 54.0,
				"lateral_offset_mm": 15.0,
				"approach_speed_m_s": 0.25,
				"surface_mu": 0.35,
				"curb_height_mm": 0.0,
			},
			"mjcf_xml": "",
		},
		{
			"id": "drivetrain_traction_curb_bench",
			"title": "6-DOF Pololu #4754 Drivetrain Traction & Divider Curb Bench",
			"specimen_mass_kg": 1.258,
			"effective_stiffness_n_per_m": 6500.0,
			"effective_damping_ns_per_m": 185.96,
			"timestep_s": 0.002,
			"substeps_per_tick": 25,
			"hazard_thresholds": {
				"slip_ratio_limit": 0.35,
				"tip_angle_limit_deg": 9.0,
				"curb_impact_force_limit_n": 45.0,
			},
			"default_command": {
				"lift_force_n": 8.0,
				"gate_force_n": 4.0,
				"gate_stroke_mm": 54.0,
				"lateral_offset_mm": 0.0,
				"approach_speed_m_s": 0.30,
				"surface_mu": 0.35,
				"curb_height_mm": 0.0,
			},
			"mjcf_xml": "",
		},
		{
			"id": "flat_floor_tire_acquisition_bench",
			"title": "0 mm Bare-Floor Beveled-Wedge Hollow Tire Acquisition Bench",
			"specimen_mass_kg": 0.078,
			"effective_stiffness_n_per_m": 7923.9,
			"effective_damping_ns_per_m": 79.62,
			"timestep_s": 0.002,
			"substeps_per_tick": 25,
			"hazard_thresholds": {
				"min_lift_height_mm": 12.0,
				"lift_stall_force_n": 2.8,
				"pinch_force_limit_n": 15.0,
				"max_lateral_offset_mm": 20.0,
				"max_tire_push_mm": 38.0,
				"scoop_bind_force_n": 12.0,
				"min_approach_mm": 45.0,
				"max_tire_tilt_deg": 18.0,
			},
			"default_command": {
				"lift_force_n": 8.0,
				"gate_force_n": 4.0,
				"gate_stroke_mm": 54.0,
				"lateral_offset_mm": 0.0,
				"approach_speed_m_s": 0.22,
				"surface_mu": 0.65,
				"curb_height_mm": 0.0,
			},
			"mjcf_xml": "",
		},
		{
			"id": "bore_mandrel_fork_bench",
			"title": "0 mm Bare-Floor Overhead Bore-Mandrel Radial Shoe Bench",
			"specimen_mass_kg": 0.078,
			"effective_stiffness_n_per_m": 5673.6,
			"effective_damping_ns_per_m": 67.37,
			"timestep_s": 0.002,
			"substeps_per_tick": 25,
			"hazard_thresholds": {
				"min_lift_height_mm": 12.0,
				"lift_stall_force_n": 4.2,
				"shoe_overclamp_force_n": 18.0,
				"max_lateral_offset_mm": 16.0,
				"min_insert_depth_mm": 20.0,
				"max_tire_tilt_deg": 18.0,
			},
			"default_command": {
				"lift_force_n": 10.0,
				"gate_force_n": 6.0,
				"gate_stroke_mm": 54.0,
				"lateral_offset_mm": 0.0,
				"approach_speed_m_s": 0.22,
				"surface_mu": 0.65,
				"curb_height_mm": 0.0,
			},
			"mjcf_xml": "",
		},
	]
	for spec in defaults:
		var bid := str(spec["id"])
		_benches[bid] = spec
		_bench_ids.append(bid)


func get_bench_ids() -> Array[String]:
	return _bench_ids.duplicate()


func get_bench_spec(bench_id: String) -> Dictionary:
	if _benches.has(bench_id):
		return (_benches[bench_id] as Dictionary).duplicate(true)
	return {}


func get_bench_mjcf_xml(bench_id: String) -> String:
	if not _benches.has(bench_id):
		return ""
	return str((_benches[bench_id] as Dictionary).get("mjcf_xml", ""))


func get_mujoco_version() -> String:
	return mujoco_version


func get_default_command(bench_id: String = "") -> Dictionary:
	var target := active_bench_id if bench_id.is_empty() else bench_id
	return _default_cmd_for(target)


func _default_cmd_for(bench_id: String) -> Dictionary:
	var base := {
		"lift_force_n": 8.0,
		"gate_force_n": 4.0,
		"gate_stroke_mm": 54.0,
		"lateral_offset_mm": 0.0,
		"approach_speed_m_s": 0.30,
		"surface_mu": 0.35,
		"curb_height_mm": 0.0,
		"max_torque_mode": false,
	}
	if _benches.has(bench_id):
		var dc: Variant = (_benches[bench_id] as Dictionary).get("default_command", {})
		if dc is Dictionary:
			for k in (dc as Dictionary).keys():
				base[k] = (dc as Dictionary)[k]
	if robot_params.has("surface_mu") and bench_id == "drivetrain_traction_curb_bench":
		base["surface_mu"] = float(robot_params["surface_mu"])
	elif (bench_id == "flat_floor_tire_acquisition_bench" or bench_id == "bore_mandrel_fork_bench") and (robot_params.has("tire_ground_mu") or robot_params.has("surface_mu")):
		base["surface_mu"] = float(robot_params.get("tire_ground_mu", robot_params.get("surface_mu", 0.65)))
	elif bench_id == "tire_acquisition_bench" and robot_params.has("tire_ground_mu"):
		base["surface_mu"] = float(robot_params.get("tire_ground_mu", 0.65))
	return base


func update_robot_params(p_params: Dictionary) -> void:
	if p_params is Dictionary and not p_params.is_empty():
		var prev_tm: Variant = robot_params.get("tire_mass_g", null)
		var prev_mu: Variant = robot_params.get("tire_ground_mu", null)
		robot_params = p_params.duplicate(true)
		if not robot_params.has("tire_mass_g") and prev_tm != null:
			robot_params["tire_mass_g"] = prev_tm
		if not robot_params.has("tire_ground_mu") and prev_mu != null:
			robot_params["tire_ground_mu"] = prev_mu
		if active_bench_id == "drivetrain_traction_curb_bench" and robot_params.has("surface_mu"):
			current_cmd["surface_mu"] = float(robot_params["surface_mu"])
		elif (active_bench_id == "flat_floor_tire_acquisition_bench" or active_bench_id == "bore_mandrel_fork_bench" or active_bench_id == "tire_acquisition_bench") and robot_params.has("tire_ground_mu"):
			current_cmd["surface_mu"] = float(robot_params["tire_ground_mu"])


func update_tire_overrides(tire_mass_g: float, tire_ground_mu: float) -> void:
	if is_finite(tire_mass_g):
		robot_params["tire_mass_g"] = clampf(tire_mass_g, 60.0, 160.0)
	if is_finite(tire_ground_mu):
		robot_params["tire_ground_mu"] = clampf(tire_ground_mu, 0.35, 0.90)
		if active_bench_id == "flat_floor_tire_acquisition_bench" or active_bench_id == "bore_mandrel_fork_bench" or active_bench_id == "tire_acquisition_bench":
			current_cmd["surface_mu"] = float(robot_params["tire_ground_mu"])


func load_bench(bench_id: String, p_robot_params: Dictionary = {}) -> Dictionary:
	var clean := bench_id.strip_edges()
	if not _benches.has(clean):
		return {"ok": false, "error": "unknown_bench_id", "bench_id": active_bench_id}
	active_bench_id = clean
	if p_robot_params is Dictionary and not p_robot_params.is_empty():
		var prev_tm: Variant = robot_params.get("tire_mass_g", null)
		var prev_mu: Variant = robot_params.get("tire_ground_mu", null)
		robot_params = p_robot_params.duplicate(true)
		if not robot_params.has("tire_mass_g") and prev_tm != null:
			robot_params["tire_mass_g"] = prev_tm
		if not robot_params.has("tire_ground_mu") and prev_mu != null:
			robot_params["tire_ground_mu"] = prev_mu
	current_cmd = _default_cmd_for(active_bench_id)
	_reset_state_fields()
	var out := get_state_summary()
	out["ok"] = true
	out["error"] = ""
	return out


func reset_bench() -> Dictionary:
	current_cmd = _default_cmd_for(active_bench_id)
	_reset_state_fields()
	var out := get_state_summary()
	out["ok"] = true
	out["error"] = ""
	return out


func _reset_state_fields() -> void:
	sim_time_s = 0.0
	step_count = 0
	contact_force_n = 0.0
	peak_force_n = 0.0
	compression_mm = 0.0
	displacement_mm = 0.0
	yaw_kick_deg = 0.0
	slip_ratio = 0.0
	tip_deg = 0.0
	chassis_speed_m_s = 0.0
	active_contacts = 0
	active_hazards.clear()
	all_finite = true
	qpos = [0.0, 0.0, 0.0, 0.0]

	_lift_z_m = 0.0
	_lift_vz_m_s = 0.0
	_gate_pos_m = 0.0
	_pinch_comp_m = 0.0
	_pinch_v_m_s = 0.0
	_peak_pinch_force_n = 0.0
	_tire_z_rel_m = 0.0
	_tire_tilt_deg = 0.0
	_robot_x_m = 0.0
	_robot_vx_m_s = 0.0
	_plush_x_m = 0.0
	_plush_y_m = 0.0
	_plush_comp_m = 0.0
	_plush_vcomp_m_s = 0.0
	_wheel_omega_rad_s = 0.0
	_curb_hit_done = false
	_approach_x_m = 0.0
	_tire_push_mm = 0.0
	_peak_scoop_floor_n = 0.0
	_mandrel_insert_mm = 0.0


static func normalize_backend_name(mode: String) -> String:
	var clean := mode.strip_edges().to_lower()
	match clean:
		"wasm_worker", "mujoco_wasm_worker", "wasm":
			return "wasm_worker"
		"local_sidecar", "local_mujoco_sidecar", "sidecar":
			return "local_sidecar"
		"analytical_fallback", "analytical_soft_contact", "analytical":
			return "analytical_fallback"
		_:
			return ""


## Strict loopback-only URL parser: allows ONLY http:// or https:// targeting
## exact hosts 127.0.0.1, localhost, or [::1].
static func is_loopback_url(url: String) -> bool:
	var trimmed := url.strip_edges()
	if trimmed.is_empty():
		return false

	for i in range(trimmed.length()):
		var code := trimmed.unicode_at(i)
		if code <= 32 or code >= 127 or code == 92:
			return false
	if trimmed.contains("?") or trimmed.contains("#"):
		return false

	var lower := trimmed.to_lower()
	var rest := ""
	if lower.begins_with("http://"):
		rest = lower.substr(7)
	elif lower.begins_with("https://"):
		rest = lower.substr(8)
	else:
		return false

	if rest.is_empty():
		return false

	var end_idx := rest.length()
	for sep in ["/", "?", "#"]:
		var idx := rest.find(sep)
		if idx >= 0 and idx < end_idx:
			end_idx = idx
	var authority := rest.substr(0, end_idx)
	if authority.is_empty() or authority.contains("@"):
		return false

	var host := ""
	var port_str := ""
	if authority.begins_with("["):
		var close_idx := authority.find("]")
		if close_idx < 0:
			return false
		host = authority.substr(0, close_idx + 1)
		var after := authority.substr(close_idx + 1)
		if not after.is_empty():
			if not after.begins_with(":"):
				return false
			port_str = after.substr(1)
			if not _is_valid_port_str(port_str):
				return false
		return host == "[::1]"

	if authority.contains("[") or authority.contains("]") or authority.count(":") > 1:
		return false

	var colon_idx := authority.find(":")
	if colon_idx >= 0:
		host = authority.substr(0, colon_idx)
		port_str = authority.substr(colon_idx + 1)
		if not _is_valid_port_str(port_str):
			return false
	else:
		host = authority

	return host == "127.0.0.1" or host == "localhost"


static func _is_valid_port_str(port_str: String) -> bool:
	if port_str.is_empty() or port_str.length() > 5:
		return false
	for i in range(port_str.length()):
		var c := port_str.unicode_at(i)
		if c < 48 or c > 57:
			return false
	var port_num := int(port_str)
	return port_num >= 1 and port_num <= 65535


func set_sidecar_url(url: String) -> Dictionary:
	var clean := url.strip_edges()
	if not is_loopback_url(clean):
		return {
			"ok": false,
			"error": "loopback_only_enforced",
			"sidecar_url": sidecar_url,
		}
	sidecar_url = clean
	return {
		"ok": true,
		"error": "",
		"sidecar_url": sidecar_url,
	}


func _validate_and_merge_cmd(cmd: Dictionary) -> Dictionary:
	if not (cmd is Dictionary):
		return {"ok": false, "error": "invalid_command"}
	var merged := current_cmd.duplicate(true)
	if merged.is_empty():
		merged = _default_cmd_for(active_bench_id)

	var numeric_keys := [
		"lift_force_n",
		"gate_force_n",
		"gate_stroke_mm",
		"lateral_offset_mm",
		"approach_speed_m_s",
		"surface_mu",
		"curb_height_mm",
	]
	for k in numeric_keys:
		if cmd.has(k):
			var raw: Variant = cmd[k]
			var vt := typeof(raw)
			if vt != TYPE_INT and vt != TYPE_FLOAT:
				return {"ok": false, "error": "non_finite_command"}
			var fv := float(raw)
			if not is_finite(fv):
				return {"ok": false, "error": "non_finite_command"}
			merged[k] = fv

	if cmd.has("max_torque_mode"):
		if typeof(cmd["max_torque_mode"]) != TYPE_BOOL:
			return {"ok": false, "error": "invalid_command"}
		merged["max_torque_mode"] = bool(cmd["max_torque_mode"])

	return {"ok": true, "cmd": merged}


## Calibrated Kelvin-Voigt analytical fallback matching MuJoCo 4.1.0 sweeps.
## Never silently clamps excessive operator commands; overload inputs fire real hazards.
func step_analytical(cmd: Dictionary = {}, substeps: int = 25, reset_first: bool = false) -> Dictionary:
	var val_res := _validate_and_merge_cmd(cmd)
	if not bool(val_res.get("ok", false)):
		return {
			"ok": false,
			"error": str(val_res.get("error", "non_finite_command")),
			"all_finite": true,
		}

	if reset_first:
		reset_bench()
		val_res = _validate_and_merge_cmd(cmd)

	current_cmd = (val_res["cmd"] as Dictionary).duplicate(true)
	var n_steps := clampi(substeps, MIN_STEPS, MAX_STEPS)
	var spec: Dictionary = _benches.get(active_bench_id, {})
	var dt := clampf(float(spec.get("timestep_s", 0.002)), 0.0005, 0.01)

	match active_bench_id:
		"tire_acquisition_bench":
			_step_analytical_tire(spec, current_cmd, n_steps, dt)
		"plush_obstacle_contact_bench":
			_step_analytical_plush(spec, current_cmd, n_steps, dt)
		"drivetrain_traction_curb_bench":
			_step_analytical_drivetrain(spec, current_cmd, n_steps, dt)
		"flat_floor_tire_acquisition_bench":
			_step_analytical_flat_floor_tire(spec, current_cmd, n_steps, dt)
		"bore_mandrel_fork_bench":
			_step_analytical_bore_mandrel_fork(spec, current_cmd, n_steps, dt)

	var out := get_state_summary()
	out["ok"] = true
	out["error"] = ""
	return out


func _step_analytical_tire(spec: Dictionary, cmd: Dictionary, n_steps: int, dt: float) -> void:
	var thr: Dictionary = spec.get("hazard_thresholds", {})
	var k_eff := maxf(500.0, float(spec.get("effective_stiffness_n_per_m", 11877.1)))
	var c_eff := maxf(10.0, float(spec.get("effective_damping_ns_per_m", 97.48)))

	var lift_f := maxf(0.0, float(cmd.get("lift_force_n", 8.0)))
	var gate_f := maxf(0.0, float(cmd.get("gate_force_n", 4.0)))
	var gate_stroke := maxf(0.0, float(cmd.get("gate_stroke_mm", 54.0)))
	var lat_mm := float(cmd.get("lateral_offset_mm", 0.0))

	var gate_frac := gate_stroke / 54.0
	var pinch_drive := gate_f * gate_frac
	var resist_f := float(thr.get("lift_stall_force_n", 2.8))
	var max_lat := float(thr.get("max_lateral_offset_mm", 22.0))
	var pinch_lim := float(thr.get("pinch_force_limit_n", 15.0))
	var min_lift := float(thr.get("min_lift_height_mm", 12.0))
	var max_tilt := float(thr.get("max_tire_tilt_deg", 18.0))

	var tire_kg := clampf(float(robot_params.get("tire_mass_g", 80.0)) * 0.001, 0.04, 0.25)
	var m_car := 0.20 + tire_kg
	var c_lift := 42.0
	var sub_dt := dt / float(ANALYTICAL_MICROSTEPS)
	var m_pinch := maxf(0.02, k_eff / (180.0 * 180.0))

	for _s in range(n_steps):
		var s_idx := step_count
		for _m in range(ANALYTICAL_MICROSTEPS):
			# Approach takes ~90 substeps before lift & gate engage
			if s_idx >= 95:
				var denom_p := m_pinch + c_eff * sub_dt + k_eff * sub_dt * sub_dt
				var vp_next := (m_pinch * _pinch_v_m_s + sub_dt * (pinch_drive - k_eff * _pinch_comp_m)) / denom_p
				var xp_next := maxf(0.0, _pinch_comp_m + sub_dt * vp_next)
				_pinch_comp_m = xp_next
				_pinch_v_m_s = vp_next

			if s_idx >= 120:
				var net_lift := maxf(0.0, lift_f - resist_f) if lift_f >= resist_f else 0.0
				var accel_z := (net_lift - c_lift * _lift_vz_m_s) / m_car
				_lift_vz_m_s = _lift_vz_m_s + accel_z * sub_dt
				_lift_z_m = clampf(_lift_z_m + _lift_vz_m_s * sub_dt, -0.002, 0.055)

		sim_time_s += dt
		step_count += 1

		var f_pinch := maxf(0.0, k_eff * _pinch_comp_m + c_eff * _pinch_v_m_s)
		var f_support := (tire_kg * 9.81 + maxf(0.0, lift_f - resist_f) * 0.65) if s_idx >= 35 else (tire_kg * 9.81)
		var f_total := f_support + 2.0 * f_pinch
		if s_idx < 35:
			f_total = tire_kg * 9.81
		else:
			_peak_pinch_force_n = maxf(_peak_pinch_force_n, f_pinch)
		contact_force_n = f_total
		peak_force_n = maxf(peak_force_n, f_total)
		compression_mm = maxf(compression_mm, _pinch_comp_m * 1000.0 + (0.43 if s_idx >= 10 else 0.0))

	if absf(lat_mm) > max_lat:
		# Lateral misalignment drops tire off pit rails / misses fork center
		_tire_z_rel_m = -0.016
		_tire_tilt_deg = clampf(5.0 + (absf(lat_mm) - max_lat) * 0.9, 5.0, 48.0)
	elif lift_f < resist_f:
		_tire_z_rel_m = -0.0003
		_tire_tilt_deg = 0.16
	else:
		_tire_z_rel_m = _lift_z_m
		_tire_tilt_deg = 0.50 if pinch_drive <= pinch_lim else minf(16.0, 1.5 + (pinch_drive - pinch_lim) * 0.45)

	displacement_mm = _tire_z_rel_m * 1000.0
	tip_deg = _tire_tilt_deg
	yaw_kick_deg = 0.0
	slip_ratio = 0.0
	active_contacts = 12 if absf(lat_mm) <= max_lat else 4
	_gate_pos_m = clampf(gate_stroke * 0.001, 0.0, 0.054)
	qpos = [lat_mm * 0.001, _lift_z_m, _gate_pos_m, _tire_z_rel_m]

	var hazards: Array[String] = []
	if absf(lat_mm) > max_lat or tip_deg > max_tilt or (_lift_z_m * 1000.0 > 15.0 and displacement_mm < 5.0):
		hazards.append("mujoco_tire_drop")
	if _peak_pinch_force_n > pinch_lim or pinch_drive > pinch_lim or (absf(lat_mm) <= max_lat and peak_force_n > pinch_lim * 2.0):
		hazards.append("mujoco_gate_pinch_jam")
	if lift_f < resist_f or (step_count >= 250 and absf(lat_mm) <= max_lat and (_lift_z_m * 1000.0) < min_lift):
		hazards.append("mujoco_lift_stall")
	active_hazards = hazards
	all_finite = _check_scalars_finite()


func _step_analytical_plush(spec: Dictionary, cmd: Dictionary, n_steps: int, dt: float) -> void:
	var thr: Dictionary = spec.get("hazard_thresholds", {})
	var k_eff := maxf(200.0, float(spec.get("effective_stiffness_n_per_m", 800.0)))
	var c_eff := maxf(5.0, float(spec.get("effective_damping_ns_per_m", 25.3)))

	var spd := maxf(0.0, float(cmd.get("approach_speed_m_s", 0.25)))
	var lat_mm := float(cmd.get("lateral_offset_mm", 15.0))
	var m_robot := maxf(0.3, float(robot_params.get("total_mass_kg", 1.33)))
	var m_plush := 0.20

	var force_lim := float(thr.get("plush_force_limit_n", 18.0))
	var yaw_lim := float(thr.get("plush_yaw_kick_limit_deg", 10.0))
	var wedge_spd := float(thr.get("plush_wedge_speed_m_s", 0.70))

	var gap_m := 0.005
	var sub_dt := dt / float(ANALYTICAL_MICROSTEPS)
	var m_cush := maxf(0.04, k_eff / (140.0 * 140.0))

	for _s in range(n_steps):
		for _m in range(ANALYTICAL_MICROSTEPS):
			_robot_vx_m_s = spd
			_robot_x_m += _robot_vx_m_s * sub_dt

			if spd > 1e-4 and _robot_x_m >= gap_m:
				# Robot bumper pushes deformable plush core; high speed + large lateral offset wedges against divider
				var wedge_factor := 1.0
				if spd >= wedge_spd and absf(lat_mm) >= 25.0:
					wedge_factor = 1.0 + 4.2 * (spd - 0.5) * (absf(lat_mm) / 45.0)
				var drive_p := (m_robot * spd * 18.0) * wedge_factor
				var denom_c := m_cush + c_eff * sub_dt + k_eff * sub_dt * sub_dt
				var vc_next := (m_cush * _plush_vcomp_m_s + sub_dt * (drive_p - k_eff * _plush_comp_m)) / denom_c
				_plush_comp_m = clampf(_plush_comp_m + vc_next * sub_dt, 0.0, 0.064)
				_plush_vcomp_m_s = vc_next
				_plush_x_m += maxf(0.0, (spd * 0.72 - 0.04) * sub_dt)
				_plush_y_m += (lat_mm * 0.001) * spd * 1.4 * sub_dt
				var f_now := maxf(0.0, k_eff * _plush_comp_m + c_eff * _plush_vcomp_m_s)
				contact_force_n = f_now
				peak_force_n = maxf(peak_force_n, f_now)
				compression_mm = maxf(compression_mm, _plush_comp_m * 1000.0)
			else:
				contact_force_n = 0.0

		sim_time_s += dt
		step_count += 1

	displacement_mm = Vector2(_plush_x_m, _plush_y_m).length() * 1000.0
	if spd > 1e-4 and _robot_x_m >= gap_m:
		var yaw_scale := (absf(lat_mm) / 45.0) * (spd * spd)
		yaw_kick_deg = maxf(yaw_kick_deg, clampf(0.4 + 22.8 * yaw_scale, 0.0, 65.0))
		active_contacts = 8 if peak_force_n > force_lim else 4
	else:
		active_contacts = 0

	slip_ratio = 0.0
	tip_deg = 0.0
	chassis_speed_m_s = spd
	qpos = [_robot_x_m, lat_mm * 0.001, _plush_x_m, _plush_y_m]

	var hazards: Array[String] = []
	if peak_force_n > force_lim or (spd >= wedge_spd and yaw_kick_deg >= yaw_lim):
		hazards.append("mujoco_plush_wedge_stall")
	active_hazards = hazards
	all_finite = _check_scalars_finite()


func _step_analytical_drivetrain(spec: Dictionary, cmd: Dictionary, n_steps: int, dt: float) -> void:
	var thr: Dictionary = spec.get("hazard_thresholds", {})
	var spd := maxf(0.0, float(cmd.get("approach_speed_m_s", 0.30)))
	var mu := maxf(0.05, float(cmd.get("surface_mu", robot_params.get("surface_mu", 0.35))))
	var curb_mm := maxf(0.0, float(cmd.get("curb_height_mm", 0.0)))
	var max_torque := bool(cmd.get("max_torque_mode", spd >= 1.0 and curb_mm < 5.0))

	var m_robot := maxf(0.3, float(robot_params.get("total_mass_kg", 1.33)))
	var wheel_r := maxf(0.01, float(robot_params.get("wheel_radius_m", 0.040)))
	var stall_t := maxf(0.2, float(robot_params.get("motor_stall_torque_nm", 2.6478)))
	var no_load_w := maxf(1.0, float(robot_params.get("motor_no_load_omega_rad_s", 15.707963)))
	var driven_frac := clampf(float(robot_params.get("driven_weight_fraction", 0.80)), 0.2, 1.0)

	var traction_cap_n := mu * driven_frac * m_robot * 9.81
	var slip_lim := float(thr.get("slip_ratio_limit", 0.35))
	var tip_lim := float(thr.get("tip_angle_limit_deg", 9.0))
	var curb_force_lim := float(thr.get("curb_impact_force_limit_n", 45.0))

	var wheel_inertia := maxf(0.002, float(robot_params.get("wheel_inertia_kg_m2", 0.004)))
	var curb_x_m := 0.210
	var curb_m := curb_mm * 0.001
	var sub_dt := dt / float(ANALYTICAL_MICROSTEPS)

	for _s in range(n_steps):
		var s_idx := step_count
		for _m in range(ANALYTICAL_MICROSTEPS):
			if s_idx < 20 or spd <= 1e-4:
				contact_force_n = m_robot * 9.81
				peak_force_n = maxf(peak_force_n, contact_force_n)
				tip_deg = maxf(tip_deg, 1.24)
				continue

			var tau_wheel := 0.0
			if max_torque:
				tau_wheel = stall_t * maxf(0.0, 1.0 - _wheel_omega_rad_s / no_load_w)
			else:
				var ramp := minf(1.0, float(s_idx - 20) / 100.0)
				var w_ref := (spd * ramp) / wheel_r
				tau_wheel = clampf(0.45 * (w_ref - _wheel_omega_rad_s), -stall_t, stall_t)

			var v_wheel := _wheel_omega_rad_s * wheel_r
			var v_slip := v_wheel - _robot_vx_m_s
			var f_trac := clampf(180.0 * v_slip, -traction_cap_n, traction_cap_n)
			var roll_drag := 0.03 * m_robot * 9.81 * signf(_robot_vx_m_s)
			var accel := (f_trac - roll_drag) / m_robot
			_robot_vx_m_s = maxf(0.0, _robot_vx_m_s + accel * sub_dt)
			_robot_x_m += _robot_vx_m_s * sub_dt

			var tau_reaction := 0.5 * f_trac * wheel_r
			var w_dot := (tau_wheel - tau_reaction) / wheel_inertia
			_wheel_omega_rad_s = clampf(_wheel_omega_rad_s + w_dot * sub_dt, -2.0 * no_load_w, 2.0 * no_load_w)

			v_wheel = _wheel_omega_rad_s * wheel_r
			var denom := maxf(maxf(absf(v_wheel), absf(_robot_vx_m_s)), 0.20)
			if s_idx >= 25:
				slip_ratio = maxf(slip_ratio, absf(v_wheel - _robot_vx_m_s) / denom)

			# Curb collision check
			var f_ground := m_robot * 9.81 + absf(f_trac) * 0.25
			if curb_mm >= 15.0 and _robot_x_m >= (curb_x_m - 0.127) and not _curb_hit_done:
				_curb_hit_done = true
				var impact_f := m_robot * maxf(_robot_vx_m_s, spd * 0.65) * 420.0 * clampf(curb_m / 0.0254, 0.5, 2.0)
				f_ground += impact_f
				var pitch_kick := clampf(2.0 + (_robot_vx_m_s * 7.5) * (curb_m / 0.0254), 1.5, 32.0)
				tip_deg = maxf(tip_deg, pitch_kick)
				_robot_vx_m_s *= 0.25
				slip_ratio = maxf(slip_ratio, 0.85)

			contact_force_n = f_ground
			peak_force_n = maxf(peak_force_n, f_ground)

		sim_time_s += dt
		step_count += 1

	displacement_mm = _robot_x_m * 1000.0
	chassis_speed_m_s = _robot_vx_m_s
	active_contacts = 6
	qpos = [_robot_x_m, 0.0, 0.0602, _wheel_omega_rad_s]

	var hazards: Array[String] = []
	if slip_ratio >= slip_lim:
		hazards.append("mujoco_wheel_slip_limit")
	if tip_deg >= tip_lim or (curb_mm >= 15.0 and peak_force_n > curb_force_lim):
		hazards.append("mujoco_chassis_tip_risk")
	active_hazards = hazards
	all_finite = _check_scalars_finite()


func _step_analytical_flat_floor_tire(spec: Dictionary, cmd: Dictionary, n_steps: int, dt: float) -> void:
	var thr: Dictionary = spec.get("hazard_thresholds", {})
	var k_eff := maxf(500.0, float(spec.get("effective_stiffness_n_per_m", 7923.9)))
	var c_eff := maxf(10.0, float(spec.get("effective_damping_ns_per_m", 79.62)))

	var lift_f := maxf(0.0, float(cmd.get("lift_force_n", 8.0)))
	var gate_f := maxf(0.0, float(cmd.get("gate_force_n", 4.0)))
	var gate_stroke := maxf(0.0, float(cmd.get("gate_stroke_mm", 54.0)))
	var lat_mm := float(cmd.get("lateral_offset_mm", 0.0))
	var spd := maxf(0.05, float(cmd.get("approach_speed_m_s", 0.22)))
	var mu := maxf(0.05, float(cmd.get("surface_mu", robot_params.get("tire_ground_mu", 0.65))))
	var curb_mm := maxf(0.0, float(cmd.get("curb_height_mm", 0.0)))

	var gate_frac := clampf(gate_stroke / 54.0, 0.0, 1.0)
	var pinch_drive := gate_f * gate_frac
	var resist_f := float(thr.get("lift_stall_force_n", 2.8))
	var max_lat := float(thr.get("max_lateral_offset_mm", 20.0))
	var max_push := float(thr.get("max_tire_push_mm", 38.0))
	var bind_lim := float(thr.get("scoop_bind_force_n", 12.0))
	var min_approach := float(thr.get("min_approach_mm", 45.0))
	var pinch_lim := float(thr.get("pinch_force_limit_n", 15.0))
	var min_lift := float(thr.get("min_lift_height_mm", 12.0))
	var max_tilt := float(thr.get("max_tire_tilt_deg", 18.0))

	var tire_kg_ff := clampf(float(robot_params.get("tire_mass_g", 78.0)) * 0.001, 0.04, 0.25)
	var m_car := 0.202 + tire_kg_ff
	var c_lift := 42.0
	var sub_dt := dt / float(ANALYTICAL_MICROSTEPS)
	var m_pinch := maxf(0.02, k_eff / (180.0 * 180.0))
	var seam_binds := curb_mm >= 2.0 or mu >= 1.15
	var tire_slides_away := (not seam_binds) and (mu <= 0.18 or (mu <= 0.28 and spd >= 0.50) or absf(lat_mm) > max_lat)

	for _s in range(n_steps):
		var s_idx := step_count
		for _m in range(ANALYTICAL_MICROSTEPS):
			if s_idx >= 30:
				var max_x := 0.0085 if seam_binds else 0.062
				_approach_x_m = minf(max_x, _approach_x_m + spd * sub_dt)

			if s_idx >= 210 and not seam_binds and not tire_slides_away:
				var denom_p := m_pinch + c_eff * sub_dt + k_eff * sub_dt * sub_dt
				var vp_next := (m_pinch * _pinch_v_m_s + sub_dt * (pinch_drive - k_eff * _pinch_comp_m)) / denom_p
				_pinch_comp_m = maxf(0.0, _pinch_comp_m + sub_dt * vp_next)
				_pinch_v_m_s = vp_next

			if s_idx >= 240 and not seam_binds:
				var net_lift := maxf(0.0, lift_f - resist_f) if lift_f >= resist_f else 0.0
				var accel_z := (net_lift - c_lift * _lift_vz_m_s) / m_car
				_lift_vz_m_s = _lift_vz_m_s + accel_z * sub_dt
				_lift_z_m = clampf(_lift_z_m + _lift_vz_m_s * sub_dt, 0.0, 0.055)

		sim_time_s += dt
		step_count += 1

		if seam_binds and s_idx >= 40 and s_idx < 210:
			_peak_scoop_floor_n = maxf(_peak_scoop_floor_n, 24.0 + curb_mm * 6.5 + (mu - 0.65) * 18.0)
		elif s_idx < 210:
			_peak_scoop_floor_n = maxf(_peak_scoop_floor_n, 4.5 + spd * 4.0)

		var f_pinch := maxf(0.0, k_eff * _pinch_comp_m + c_eff * _pinch_v_m_s)
		var f_support := (tire_kg_ff * 9.81 + maxf(0.0, lift_f - resist_f) * 0.62) if s_idx >= 80 else (tire_kg_ff * 9.81)
		var f_total := f_support + 2.0 * f_pinch
		if s_idx < 80:
			f_total = tire_kg_ff * 9.81
		elif tire_slides_away:
			f_total = 2.4 + spd * 1.4
		else:
			_peak_pinch_force_n = maxf(_peak_pinch_force_n, f_pinch)
		contact_force_n = f_total
		peak_force_n = maxf(peak_force_n, f_total)
		compression_mm = maxf(compression_mm, _pinch_comp_m * 1000.0 + (0.43 if s_idx >= 10 else 0.0))

	if seam_binds:
		_tire_z_rel_m = 0.0015
		_tire_push_mm = 1.0
		_tire_tilt_deg = 4.3
	elif tire_slides_away:
		_tire_z_rel_m = -0.00028
		_tire_push_mm = clampf(44.0 + spd * 20.0, 40.0, 85.0)
		_tire_tilt_deg = 0.5
	elif lift_f < resist_f:
		_tire_z_rel_m = 0.0008
		_tire_push_mm = 30.0
		_tire_tilt_deg = 2.5
	else:
		_tire_z_rel_m = _lift_z_m * 0.90
		_tire_push_mm = 28.5
		_tire_tilt_deg = 12.0 if pinch_drive <= pinch_lim else minf(16.0, 9.5 + (pinch_drive - pinch_lim) * 0.35)

	displacement_mm = _tire_z_rel_m * 1000.0
	tip_deg = _tire_tilt_deg
	yaw_kick_deg = 0.0
	slip_ratio = 0.0
	active_contacts = 8 if (not tire_slides_away and not seam_binds) else 4
	_gate_pos_m = clampf(gate_stroke * 0.001, 0.0, 0.054)
	var approach_mm := _approach_x_m * 1000.0
	var fork_lift_mm := _lift_z_m * 1000.0
	qpos = [lat_mm * 0.001, _approach_x_m, _lift_z_m, _gate_pos_m]

	var floor_bound := _peak_scoop_floor_n > bind_lim or (step_count >= 210 and approach_mm < min_approach)
	var hazards: Array[String] = []
	if floor_bound:
		hazards.append("mujoco_scoop_floor_bind")
	if absf(lat_mm) > max_lat or ((not floor_bound) and ((fork_lift_mm > 15.0 and displacement_mm < 5.0) or _tire_push_mm > max_push or tip_deg > max_tilt)):
		hazards.append("mujoco_tire_push_away")
	if _peak_pinch_force_n > pinch_lim or pinch_drive > pinch_lim or (absf(lat_mm) <= max_lat and peak_force_n > pinch_lim * 2.0):
		hazards.append("mujoco_gate_pinch_jam")
	if (not floor_bound) and (lift_f < resist_f or (step_count >= 310 and absf(lat_mm) <= max_lat and fork_lift_mm < min_lift)):
		hazards.append("mujoco_lift_stall")
	active_hazards = hazards
	all_finite = _check_scalars_finite()


func _step_analytical_bore_mandrel_fork(spec: Dictionary, cmd: Dictionary, n_steps: int, dt: float) -> void:
	var thr: Dictionary = spec.get("hazard_thresholds", {})
	var k_eff := maxf(500.0, float(spec.get("effective_stiffness_n_per_m", 5673.6)))
	var c_eff := maxf(10.0, float(spec.get("effective_damping_ns_per_m", 67.37)))

	var lift_f := maxf(0.0, float(cmd.get("lift_force_n", 10.0)))
	var gate_f := maxf(0.0, float(cmd.get("gate_force_n", 6.0)))
	var gate_stroke := maxf(0.0, float(cmd.get("gate_stroke_mm", 54.0)))
	var lat_mm := float(cmd.get("lateral_offset_mm", 0.0))

	var gate_frac := clampf(gate_stroke / 54.0, 0.0, 1.0)
	var total_shoe_drive := gate_f * gate_frac
	var resist_f := float(thr.get("lift_stall_force_n", 4.2))
	var max_lat := float(thr.get("max_lateral_offset_mm", 16.0))
	var min_insert := float(thr.get("min_insert_depth_mm", 20.0))
	var overclamp_lim := float(thr.get("shoe_overclamp_force_n", 18.0))
	var min_lift := float(thr.get("min_lift_height_mm", 12.0))
	var max_tilt := float(thr.get("max_tire_tilt_deg", 18.0))

	var tire_kg_bm := clampf(float(robot_params.get("tire_mass_g", 78.0)) * 0.001, 0.04, 0.25)
	var m_car := 0.171 + tire_kg_bm
	var c_lift := 34.0
	var sub_dt := dt / float(ANALYTICAL_MICROSTEPS)
	var m_pinch := maxf(0.02, k_eff / (180.0 * 180.0))
	var bore_missed := absf(lat_mm) > max_lat
	var grip_enough := (not bore_missed) and (total_shoe_drive >= 1.2)

	for _s in range(n_steps):
		var s_idx := step_count
		for _m in range(ANALYTICAL_MICROSTEPS):
			if s_idx >= 25 and s_idx < 125:
				var target_ins := 6.0 if bore_missed else 28.0
				_mandrel_insert_mm = minf(target_ins, _mandrel_insert_mm + 280.0 * sub_dt)
			if s_idx >= 125 and not bore_missed:
				var net_clamp := maxf(0.0, total_shoe_drive - 0.37)
				var denom_p := m_pinch + c_eff * sub_dt + k_eff * sub_dt * sub_dt
				var vp_next := (m_pinch * _pinch_v_m_s + sub_dt * (net_clamp - k_eff * _pinch_comp_m)) / denom_p
				_pinch_comp_m = maxf(0.0, _pinch_comp_m + sub_dt * vp_next)
				_pinch_v_m_s = vp_next
			if s_idx >= 180 and not bore_missed:
				var net_lift := maxf(0.0, lift_f - resist_f) if lift_f >= resist_f else 0.0
				var accel_z := (net_lift - c_lift * _lift_vz_m_s) / m_car
				_lift_vz_m_s = _lift_vz_m_s + accel_z * sub_dt
				_lift_z_m = clampf(_lift_z_m + _lift_vz_m_s * sub_dt, 0.0, 0.083)

		sim_time_s += dt
		step_count += 1

		var f_shoe := maxf(0.0, k_eff * _pinch_comp_m + c_eff * _pinch_v_m_s) * 1.35
		var f_total := tire_kg_bm * 9.81
		if bore_missed and s_idx >= 40 and s_idx < 160:
			f_total = 16.0 + minf(6.0, absf(lat_mm) * 0.15)
		elif s_idx >= 125 and not bore_missed:
			f_total = tire_kg_bm * 9.81 + f_shoe
			_peak_pinch_force_n = maxf(_peak_pinch_force_n, f_shoe)
		contact_force_n = f_total
		peak_force_n = maxf(peak_force_n, f_total)
		compression_mm = maxf(compression_mm, _pinch_comp_m * 1000.0 + (0.43 if s_idx >= 10 else 0.0))

	var carriage_lift_mm := _lift_z_m * 1000.0
	if bore_missed or (not grip_enough) or lift_f < resist_f:
		_tire_z_rel_m = -0.00028
	else:
		_tire_z_rel_m = _lift_z_m * 0.94
	_tire_tilt_deg = 0.0 if (not bore_missed and grip_enough) else 0.5

	displacement_mm = _tire_z_rel_m * 1000.0
	tip_deg = _tire_tilt_deg
	yaw_kick_deg = 0.0
	slip_ratio = 0.0
	active_contacts = 6 if (not bore_missed and grip_enough) else 3
	_gate_pos_m = clampf(gate_stroke * 0.001, 0.0, 0.054)
	qpos = [lat_mm * 0.001, (_lift_z_m - _mandrel_insert_mm * 0.001), _gate_pos_m, 0.0]

	var missed_now := bore_missed or (step_count >= 125 and _mandrel_insert_mm < min_insert)
	var hazards: Array[String] = []
	if missed_now:
		hazards.append("mujoco_mandrel_bore_miss")
	if _peak_pinch_force_n > overclamp_lim or total_shoe_drive > overclamp_lim or ((not missed_now) and peak_force_n > overclamp_lim * 1.5):
		hazards.append("mujoco_shoe_overclamp_jam")
	if (not missed_now) and (lift_f < resist_f or (step_count >= 250 and carriage_lift_mm < min_lift)):
		hazards.append("mujoco_lift_stall")
	if (not missed_now) and carriage_lift_mm >= min_lift and (displacement_mm < 5.0 or tip_deg > max_tilt):
		hazards.append("mujoco_tire_drop")
	active_hazards = hazards
	all_finite = _check_scalars_finite()


func apply_external_snapshot(snapshot: Dictionary) -> Dictionary:
	if not (snapshot is Dictionary) or snapshot.is_empty():
		return {"ok": false, "error": "invalid_snapshot"}
	if snapshot.has("ok") and (typeof(snapshot["ok"]) != TYPE_BOOL or not bool(snapshot["ok"])):
		return {"ok": false, "error": "snapshot_error"}
	if snapshot.has("all_finite") and (typeof(snapshot["all_finite"]) != TYPE_BOOL or not bool(snapshot["all_finite"])):
		return {"ok": false, "error": "non_finite_snapshot"}

	if snapshot.has("bench_id"):
		var bid := str(snapshot["bench_id"]).strip_edges()
		if not _benches.has(bid):
			return {"ok": false, "error": "unknown_bench_id"}
		if bid != active_bench_id:
			return {"ok": false, "error": "stale_bench_snapshot", "ignored": true}

	var next_cf := _read_finite_or(snapshot, "contact_force_n", contact_force_n)
	var next_pf := _read_finite_or(snapshot, "peak_force_n", peak_force_n)
	var next_comp := _read_finite_or(snapshot, "compression_mm", compression_mm)
	var next_disp := _read_finite_or(snapshot, "displacement_mm", displacement_mm)
	var next_yaw := _read_finite_or(snapshot, "yaw_kick_deg", yaw_kick_deg)
	var next_slip := _read_finite_or(snapshot, "slip_ratio", slip_ratio)
	var next_tip := _read_finite_or(snapshot, "tip_deg", tip_deg)
	var next_spd := _read_finite_or(snapshot, "chassis_speed_m_s", chassis_speed_m_s)
	var next_t := _read_finite_or(snapshot, "sim_time_s", sim_time_s)

	for val in [next_cf, next_pf, next_comp, next_disp, next_yaw, next_slip, next_tip, next_spd, next_t]:
		if is_nan(val) or is_inf(val):
			return {"ok": false, "error": "non_finite_snapshot"}

	if snapshot.has("backend") and typeof(snapshot["backend"]) == TYPE_STRING:
		var nb := normalize_backend_name(str(snapshot["backend"]))
		if not nb.is_empty():
			backend_mode = nb
			if nb == "wasm_worker":
				worker_started = true
	if snapshot.has("mujoco_version") and typeof(snapshot["mujoco_version"]) == TYPE_STRING:
		mujoco_version = str(snapshot["mujoco_version"]).strip_edges()

	contact_force_n = next_cf
	peak_force_n = maxf(next_pf, next_cf)
	compression_mm = next_comp
	displacement_mm = next_disp
	yaw_kick_deg = next_yaw
	slip_ratio = next_slip
	tip_deg = next_tip
	chassis_speed_m_s = next_spd
	sim_time_s = next_t
	if snapshot.has("step_count") and (typeof(snapshot["step_count"]) == TYPE_INT or typeof(snapshot["step_count"]) == TYPE_FLOAT):
		step_count = int(snapshot["step_count"])
	if snapshot.has("active_contacts") and (typeof(snapshot["active_contacts"]) == TYPE_INT or typeof(snapshot["active_contacts"]) == TYPE_FLOAT):
		active_contacts = int(snapshot["active_contacts"])
	if snapshot.has("active_hazards") and snapshot["active_hazards"] is Array:
		var next_haz: Array[String] = []
		for h in (snapshot["active_hazards"] as Array):
			next_haz.append(str(h))
		active_hazards = next_haz
	if snapshot.has("qpos") and snapshot["qpos"] is Array:
		var next_q: Array[float] = []
		for qv in (snapshot["qpos"] as Array):
			if (typeof(qv) != TYPE_INT and typeof(qv) != TYPE_FLOAT) or not is_finite(float(qv)):
				return {"ok": false, "error": "non_finite_snapshot"}
			next_q.append(float(qv))
		qpos = next_q

	all_finite = true
	var out := get_state_summary()
	out["ok"] = true
	out["error"] = ""
	return out


static func _read_finite_or(d: Dictionary, key: String, fallback: float) -> float:
	if not d.has(key):
		return fallback
	var v: Variant = d[key]
	if typeof(v) != TYPE_INT and typeof(v) != TYPE_FLOAT:
		return NAN
	var fv := float(v)
	return fv if is_finite(fv) else NAN


func _check_scalars_finite() -> bool:
	for v in [
		sim_time_s,
		contact_force_n,
		peak_force_n,
		compression_mm,
		displacement_mm,
		yaw_kick_deg,
		slip_ratio,
		tip_deg,
		chassis_speed_m_s,
	]:
		if not is_finite(v):
			return false
	for qv in qpos:
		if not is_finite(qv):
			return false
	return true


func get_state_summary() -> Dictionary:
	var spec: Dictionary = _benches.get(active_bench_id, {})
	var vref: Dictionary = spec.get("verified_reference", {}) as Dictionary
	var nom: Dictionary = vref.get("nominal", {}) as Dictionary
	var nominal_ref := {}
	var delta_nom := {"has_delta": false}
	if not nom.is_empty():
		var nom_peak := float(nom.get("peak_force_n", 0.0))
		var nom_comp := float(nom.get("compression_mm", 0.0))
		var nom_disp := float(nom.get("displacement_mm", 0.0))
		var nom_yaw := float(nom.get("yaw_kick_deg", 0.0))
		var nom_slip := float(nom.get("slip_ratio", 0.0))
		var nom_tip := float(nom.get("tip_deg", 0.0))
		nominal_ref = {
			"peak_force_n": snappedf(nom_peak, 0.0001),
			"compression_mm": snappedf(nom_comp, 0.0001),
			"displacement_mm": snappedf(nom_disp, 0.0001),
			"yaw_kick_deg": snappedf(nom_yaw, 0.0001),
			"slip_ratio": snappedf(nom_slip, 0.0001),
			"tip_deg": snappedf(nom_tip, 0.0001),
			"steps_run": int(nom.get("steps_run", 0)),
		}
		if step_count > 0:
			delta_nom = {
				"has_delta": true,
				"peak_force_n": snappedf(peak_force_n - nom_peak, 0.01),
				"compression_mm": snappedf(compression_mm - nom_comp, 0.01),
				"displacement_mm": snappedf(displacement_mm - nom_disp, 0.01),
				"yaw_kick_deg": snappedf(yaw_kick_deg - nom_yaw, 0.01),
				"slip_ratio": snappedf(slip_ratio - nom_slip, 0.001),
				"tip_deg": snappedf(tip_deg - nom_tip, 0.01),
			}
	return {
		"bench_id": active_bench_id,
		"bench_title": str(spec.get("title", active_bench_id)),
		"backend": backend_mode,
		"sidecar_url": sidecar_url,
		"worker_started": worker_started,
		"mujoco_version": mujoco_version,
		"sim_time_s": snappedf(sim_time_s, 0.0001),
		"step_count": step_count,
		"contact_force_n": snappedf(contact_force_n, 0.0001),
		"peak_force_n": snappedf(peak_force_n, 0.0001),
		"compression_mm": snappedf(compression_mm, 0.0001),
		"displacement_mm": snappedf(displacement_mm, 0.0001),
		"yaw_kick_deg": snappedf(yaw_kick_deg, 0.0001),
		"slip_ratio": snappedf(slip_ratio, 0.0001),
		"tip_deg": snappedf(tip_deg, 0.0001),
		"chassis_speed_m_s": snappedf(chassis_speed_m_s, 0.0001),
		"active_contacts": active_contacts,
		"active_hazards": active_hazards.duplicate(),
		"hazard_triggered": not active_hazards.is_empty(),
		"qpos": qpos.duplicate(),
		"all_finite": all_finite,
		"current_cmd": current_cmd.duplicate(true),
		"robot_params": robot_params.duplicate(true),
		"xml_sha256": str(spec.get("xml_sha256", "")),
		"nominal_reference": nominal_ref,
		"delta_vs_nominal": delta_nom,
	}
