class_name HardwareBridge
extends RefCounted

## Hardware bench calibration import (caliper-bench/1 and tools/bench/fit_motor.py
## motor-calibration/v1) and Pico 2 firmware parameter export mapped 1:1 to
## firmware/pico2/config.py constants (read-only reference — never mutates firmware/).

const FIRMWARE_PARAMS_SCHEMA := "arena-sim/firmware-params/1"
const CALIPER_BENCH_SCHEMA := "caliper-bench/1"
const MOTOR_CALIBRATION_SCHEMA := "motor-calibration/v1"

const PICO2_PROVISIONAL_PINS: Dictionary = {
	"enc_left_a": 6,
	"enc_left_b": 7,
	"enc_right_a": 8,
	"enc_right_b": 9,
	"pwm_left": 10,
	"dir_left": 11,
	"pwm_right": 12,
	"dir_right": 13,
	"driver_enable": 14,
	"driver_fault": 15,
	"estop_sense": 16,
	"start_switch": 17,
	"i2c_sda": 4,
	"i2c_scl": 5,
	"current_left_adc": 26,
	"current_right_adc": 27,
	"battery_adc": 28,
}

const CALIPER_ROBOT_FIELDS: Array[String] = [
	"chassis_width_in",
	"chassis_length_in",
	"deck_height_mm",
	"chassis_mass_kg",
	"electronics_mass_kg",
	"motor_d_mm",
	"motor_l_mm",
	"motor_shaft_d_mm",
	"motor_shaft_l_mm",
	"motor_mass_g",
	"motor_no_load_rpm",
	"motor_stall_kg_cm",
	"source_voltage_v",
	"source_resistance_ohm",
	"wheel_diameter_mm",
	"wheel_width_mm",
	"wheel_mass_g",
	"track_mm",
	"hub_offset_mm",
	"surface_mu",
	"rolling_resistance_coeff",
]

const FIRMWARE_DISCLAIMER := (
	"UNVALIDATED simulation-derived starting values for personal hobby/learning use — "
	+ "verify on E02/E03 bench hardware before floor trials. Does not overwrite firmware/pico2/config.py."
)


static func _is_finite_num(v: Variant) -> bool:
	return (typeof(v) == TYPE_INT or typeof(v) == TYPE_FLOAT) and is_finite(float(v))


static func sample_caliper_bench_json() -> String:
	var sample := {
		"schema": CALIPER_BENCH_SCHEMA,
		"note": "Replace these example numbers with your physical caliper & E02/E03 floor trial measurements.",
		"robot": {
			"chassis_width_in": 9.95,
			"chassis_length_in": 9.95,
			"motor_l_mm": 70.2,
			"motor_shaft_l_mm": 16.0,
			"wheel_diameter_mm": 80.2,
			"track_mm": 202.0,
			"surface_mu": 0.34,
			"source_voltage_v": 11.4,
		},
		"obstacle": {
			"length_in": 5.0,
			"width_in": 4.2,
		},
	}
	return JSON.stringify(sample, "  ")


static func format_caliper_bench_json(
	cfg: RobotConfig,
	obstacle_size_in: Vector2 = Vector2(5.0, 4.2)
) -> String:
	var c := cfg if cfg != null else RobotConfig.default_config(null)
	var ox := clampf(obstacle_size_in.x, 1.0, 36.0) if is_finite(obstacle_size_in.x) else 5.0
	var oy := clampf(obstacle_size_in.y, 1.0, 36.0) if is_finite(obstacle_size_in.y) else 4.2
	var payload := {
		"schema": CALIPER_BENCH_SCHEMA,
		"note": "UNMEASURED / USER BENCH OVERRIDE exported from Arena Sim — verify on physical E02/E03 hardware with calipers.",
		"robot": {
			"chassis_width_in": snappedf(c.chassis_width_in, 0.01),
			"chassis_length_in": snappedf(c.chassis_length_in, 0.01),
			"chassis_mass_kg": snappedf(c.chassis_mass_kg, 0.005),
			"motor_l_mm": snappedf(c.motor_l_mm, 0.1),
			"motor_no_load_rpm": snappedf(c.motor_no_load_rpm, 0.1),
			"wheel_diameter_mm": snappedf(c.wheel_diameter_mm, 0.1),
			"track_mm": snappedf(c.track_mm, 0.1),
			"surface_mu": snappedf(c.surface_mu, 0.01),
			"source_voltage_v": snappedf(c.source_voltage_v, 0.05),
		},
		"obstacle": {
			"length_in": snappedf(ox, 0.05),
			"width_in": snappedf(oy, 0.05),
		},
	}
	return JSON.stringify(payload, "  ")


static func parse_caliper_or_bench_json(json_text: String, current_cfg: RobotConfig = null) -> Dictionary:
	var cleaned := json_text.strip_edges()
	if cleaned.is_empty():
		return {"ok": false, "error": "Bench/caliper JSON text cannot be empty"}

	var json := JSON.new()
	if json.parse(cleaned) != OK or not (json.data is Dictionary):
		return {
			"ok": false,
			"error": "Invalid bench JSON at line %d: %s" % [json.get_error_line(), json.get_error_message()],
		}
	var root: Dictionary = json.data as Dictionary
	var schema_str := str(root.get("schema", "")).strip_edges()

	var robot_patch: Dictionary = {}
	var obstacle_size: Variant = null
	var applied_notes: Array[String] = []

	if schema_str == MOTOR_CALIBRATION_SCHEMA:
		var m_res := _parse_motor_calibration_v1(root)
		if not bool(m_res.get("ok", false)):
			return m_res
		robot_patch = (m_res["robot_patch"] as Dictionary).duplicate(true)
		applied_notes.append(str(m_res["summary"]))
	elif schema_str == CALIPER_BENCH_SCHEMA:
		var has_any := false
		if root.has("robot"):
			if not (root["robot"] is Dictionary):
				return {"ok": false, "error": "'robot' field in caliper-bench/1 must be a JSON object"}
			var r_dict: Dictionary = root["robot"] as Dictionary
			for k_raw in r_dict.keys():
				var k := str(k_raw)
				if not (k in CALIPER_ROBOT_FIELDS):
					return {"ok": false, "error": "Unsupported caliper robot field '%s'" % k}
				if not _is_finite_num(r_dict[k_raw]):
					return {"ok": false, "error": "Caliper field '%s' must be a finite number" % k}
				robot_patch[k] = float(r_dict[k_raw])
				has_any = true
			if not robot_patch.is_empty():
				applied_notes.append("%d robot caliper field(s)" % robot_patch.size())
		if root.has("motor_calibration"):
			if not (root["motor_calibration"] is Dictionary):
				return {"ok": false, "error": "'motor_calibration' must be a JSON object"}
			var mc_res := _parse_motor_calibration_v1(root["motor_calibration"] as Dictionary)
			if not bool(mc_res.get("ok", false)):
				return mc_res
			var mp: Dictionary = mc_res["robot_patch"] as Dictionary
			for mk in mp.keys():
				robot_patch[mk] = mp[mk]
			applied_notes.append(str(mc_res["summary"]))
			has_any = true
		if root.has("obstacle"):
			if not (root["obstacle"] is Dictionary):
				return {"ok": false, "error": "'obstacle' field in caliper-bench/1 must be a JSON object"}
			var od: Dictionary = root["obstacle"] as Dictionary
			if not _is_finite_num(od.get("length_in", null)) or not _is_finite_num(od.get("width_in", null)):
				return {"ok": false, "error": "'obstacle' requires finite numeric 'length_in' and 'width_in'"}
			var olen := float(od["length_in"])
			var owid := float(od["width_in"])
			if olen < 1.0 or olen > 36.0 or owid < 1.0 or owid > 36.0:
				return {"ok": false, "error": "Obstacle caliper size must be within [1.0, 36.0] in"}
			obstacle_size = Vector2(olen, owid)
			applied_notes.append("obstacle %.2f x %.2f in" % [olen, owid])
			has_any = true
		if not has_any:
			return {"ok": false, "error": "caliper-bench/1 JSON must include 'robot', 'obstacle', or 'motor_calibration'"}
	else:
		return {
			"ok": false,
			"error": "Unsupported bench schema '%s' (expected '%s' or '%s')" % [schema_str, CALIPER_BENCH_SCHEMA, MOTOR_CALIBRATION_SCHEMA],
		}

	# Pre-validate robot_patch against a cloned RobotConfig for atomic rejection on invalid values
	if not robot_patch.is_empty() and current_cfg != null:
		var probe_res := RobotConfig.from_dict(current_cfg.to_dict(), null)
		var probe := probe_res.get("config", null) as RobotConfig
		if probe != null:
			var check_res := probe.apply_patch(robot_patch)
			if not bool(check_res.get("ok", false)):
				return {"ok": false, "error": "Invalid robot bench patch: %s" % str(check_res.get("error", "rejected"))}

	return {
		"ok": true,
		"error": "",
		"schema": schema_str,
		"robot_patch": robot_patch,
		"obstacle_size_in": obstacle_size,
		"summary": ", ".join(applied_notes),
	}


static func _parse_motor_calibration_v1(d: Dictionary) -> Dictionary:
	var k_raw: Variant = d.get("k_rpm_per_duty", null)
	if not _is_finite_num(k_raw):
		return {"ok": false, "error": "motor-calibration/v1 requires finite numeric 'k_rpm_per_duty'"}
	var k_rpm := absf(float(k_raw))
	if k_rpm < 10.0 or k_rpm > 5000.0:
		return {"ok": false, "error": "k_rpm_per_duty must be within [10, 5000] RPM (got %.2f)" % k_rpm}

	var deadband := 0.0
	if d.has("deadband_duty") and d["deadband_duty"] != null:
		if not _is_finite_num(d["deadband_duty"]):
			return {"ok": false, "error": "deadband_duty must be finite"}
		deadband = float(d["deadband_duty"])
		if deadband < -0.5 or deadband >= 0.95:
			return {"ok": false, "error": "deadband_duty out of plausible range [-0.5, 0.95)"}

	var eff_rpm := clampf(k_rpm * (1.0 - maxf(0.0, deadband)), 10.0, 5000.0)
	var patch: Dictionary = {
		"motor_id": "custom",
		"motor_no_load_rpm": snappedf(eff_rpm, 0.1),
	}
	if d.has("bus_voltage_v") and _is_finite_num(d["bus_voltage_v"]):
		var bv := float(d["bus_voltage_v"])
		if bv > 1.0 and bv <= 48.0:
			patch["source_voltage_v"] = snappedf(bv, 0.05)
	var side_str := str(d.get("side", "bench"))
	return {
		"ok": true,
		"robot_patch": patch,
		"summary": "fit_motor(%s): %.1f RPM (k=%.1f, db=%.3f)" % [side_str, eff_rpm, k_rpm, deadband],
	}


static func build_firmware_params_v1(
	cfg: RobotConfig,
	noise_profile_id: String = "nominal",
	catalog_sha256: String = ""
) -> Dictionary:
	var c := cfg if cfg != null else RobotConfig.default_config(null)
	var gates := c.evaluate_gates()
	var wheel_r_m := snappedf((c.wheel_diameter_mm * 0.5) * 0.001, 0.0001)
	var half_track_m := snappedf((c.track_mm * 0.5) * 0.001, 0.0001)
	# firmware/pico2/config.py uses PIO x1 decoding: counts per output rev = quadrature CPR / 4
	var counts_per_rev := maxi(1, int(roundf(float(c.motor_output_cpr) * 0.25)))
	var max_out_rpm := snappedf(c.motor_no_load_rpm, 0.1)
	# Conservative 80% modeled top speed at 10.5 V bus (rounded down to 5 RPM increments, capped <= 80% no-load)
	var raw_10_5v_rpm := c.motor_no_load_rpm * (10.5 / maxf(1.0, c.motor_voltage_v)) * 0.80
	var max_wheel_rpm := snappedf(clampf(floorf(raw_10_5v_rpm / 5.0) * 5.0, 15.0, max_out_rpm * 0.80), 0.1)
	var dyn_accel := float(gates.get("max_accel_m_s2", 1.5))
	var max_accel_m_s2 := snappedf(clampf(minf(0.6, dyn_accel * 0.40), 0.2, 1.5), 0.05)
	var max_brake_m_s2 := snappedf(clampf(minf(1.0, dyn_accel * 0.65), 0.4, 2.5), 0.05)
	var max_yaw_accel := snappedf(clampf(minf(4.5, max_accel_m_s2 / maxf(0.05, half_track_m)), 1.5, 6.0), 0.1)

	var constants := {
		"PWM_FREQ_HZ": 20000,
		"CONTROL_HZ": 200,
		"ENCODER_POLL_HZ": 1000,
		"LOG_EVERY_N_TICKS": 4,
		"COUNTS_PER_OUTPUT_REV": counts_per_rev,
		"MAX_OUTPUT_RPM": max_out_rpm,
		"AUTO_STOP_MS": 178000,
		"COMMAND_TIMEOUT_MS": 250,
		"START_STATIC_MS": 5000,
		"WHEEL_RADIUS_M": wheel_r_m,
		"HALF_TRACK_M": half_track_m,
		"MAX_WHEEL_RPM": max_wheel_rpm,
		"MAX_ACCEL_M_S2": max_accel_m_s2,
		"MAX_BRAKE_M_S2": max_brake_m_s2,
		"MAX_YAW_ACCEL_RAD_S2": max_yaw_accel,
		"LEFT_MOTOR_SIGN": 1,
		"RIGHT_MOTOR_SIGN": -1,
		"LEFT_ENCODER_SIGN": 1,
		"RIGHT_ENCODER_SIGN": -1,
		"CURRENT_SENSE_V_PER_A": null,
		"BATTERY_DIVIDER_RATIO": null,
	}

	return {
		"schema": FIRMWARE_PARAMS_SCHEMA,
		"status": FIRMWARE_DISCLAIMER,
		"reference_file": "firmware/pico2/config.py",
		"catalog_sha256": catalog_sha256,
		"noise_profile": HardwareNoiseProfile.normalize_profile_id(noise_profile_id),
		"robot_summary": {
			"chassis_id": c.chassis_id,
			"motor_id": c.motor_id,
			"wheel_id": c.wheel_id,
			"mechanism_id": c.mechanism_id,
			"track_mm": snappedf(c.track_mm, 0.1),
			"surface_mu": snappedf(c.surface_mu, 0.01),
			"total_mass_kg": snappedf(float(gates.get("total_mass_kg", 1.33)), 0.001),
			"sizing_box_pass": bool(gates.get("sizing_box_pass", true)),
			"motor_gap_mm": snappedf(float(gates.get("motor_gap_mm", 0.0)), 0.01),
			"motor_gap_pass": bool(gates.get("motor_gap_pass", false)),
		},
		"pins": PICO2_PROVISIONAL_PINS.duplicate(true),
		"constants": constants,
	}


static func format_pico2_config_py(
	cfg: RobotConfig,
	noise_profile_id: String = "nominal",
	catalog_sha256: String = ""
) -> String:
	var p := build_firmware_params_v1(cfg, noise_profile_id, catalog_sha256)
	var k: Dictionary = p["constants"] as Dictionary
	var rs: Dictionary = p["robot_summary"] as Dictionary
	var lines: PackedStringArray = PackedStringArray([
		"# Pico 2 (RP2350) simulation-derived configuration export (config_sim_export.py).",
		"#",
		"# WARNING: " + FIRMWARE_DISCLAIMER,
		"# Source build: chassis=%s, motor=%s, wheel=%s, track=%.1f mm, mass=%.3f kg, mu=%.2f" % [
			str(rs["chassis_id"]), str(rs["motor_id"]), str(rs["wheel_id"]),
			float(rs["track_mm"]), float(rs["total_mass_kg"]), float(rs["surface_mu"])
		],
		"# Gate status: sizing_box=%s, motor_gap=%.2f mm (%s) | noise_profile=%s" % [
			"PASS" if bool(rs["sizing_box_pass"]) else "FAIL",
			float(rs["motor_gap_mm"]),
			"PASS" if bool(rs["motor_gap_pass"]) else "FAIL",
			str(p["noise_profile"]),
		],
		"#",
		"# PROVISIONAL PIN MAP (preserved verbatim from firmware/pico2/config.py).",
		"# Review against your chosen motor driver datasheet and wiring before energizing.",
		"# Encoder outputs from the 37D motors are 5 V logic; level-shift to 3.3 V.",
		"",
		"PINS = {",
		"    \"enc_left_a\": 6, \"enc_left_b\": 7,",
		"    \"enc_right_a\": 8, \"enc_right_b\": 9,",
		"    \"pwm_left\": 10, \"dir_left\": 11,",
		"    \"pwm_right\": 12, \"dir_right\": 13,",
		"    \"driver_enable\": 14,",
		"    \"driver_fault\": 15,",
		"    \"estop_sense\": 16,",
		"    \"start_switch\": 17,",
		"    \"i2c_sda\": 4, \"i2c_scl\": 5,",
		"    \"current_left_adc\": 26, \"current_right_adc\": 27, \"battery_adc\": 28,",
		"}",
		"",
		"PWM_FREQ_HZ = %d" % int(k["PWM_FREQ_HZ"]),
		"CONTROL_HZ = %d" % int(k["CONTROL_HZ"]),
		"ENCODER_POLL_HZ = %d" % int(k["ENCODER_POLL_HZ"]),
		"LOG_EVERY_N_TICKS = %d" % int(k["LOG_EVERY_N_TICKS"]),
		"COUNTS_PER_OUTPUT_REV = %d" % int(k["COUNTS_PER_OUTPUT_REV"]),
		"MAX_OUTPUT_RPM = %.1f" % float(k["MAX_OUTPUT_RPM"]),
		"AUTO_STOP_MS = %d" % int(k["AUTO_STOP_MS"]),
		"COMMAND_TIMEOUT_MS = %d" % int(k["COMMAND_TIMEOUT_MS"]),
		"START_STATIC_MS = %d" % int(k["START_STATIC_MS"]),
		"",
		"# Conservative motion limits derived from synthetic RobotConfig — replace after E03 floor trials.",
		"WHEEL_RADIUS_M = %.4f" % float(k["WHEEL_RADIUS_M"]),
		"HALF_TRACK_M = %.4f" % float(k["HALF_TRACK_M"]),
		"MAX_WHEEL_RPM = %.1f" % float(k["MAX_WHEEL_RPM"]),
		"MAX_ACCEL_M_S2 = %.2f" % float(k["MAX_ACCEL_M_S2"]),
		"MAX_BRAKE_M_S2 = %.2f" % float(k["MAX_BRAKE_M_S2"]),
		"MAX_YAW_ACCEL_RAD_S2 = %.1f" % float(k["MAX_YAW_ACCEL_RAD_S2"]),
		"",
		"# Sign conventions: +1 drives the robot forward on that side. Check on the bench and flip if needed.",
		"LEFT_MOTOR_SIGN = %d" % int(k["LEFT_MOTOR_SIGN"]),
		"RIGHT_MOTOR_SIGN = %d" % int(k["RIGHT_MOTOR_SIGN"]),
		"LEFT_ENCODER_SIGN = %d" % int(k["LEFT_ENCODER_SIGN"]),
		"RIGHT_ENCODER_SIGN = %d" % int(k["RIGHT_ENCODER_SIGN"]),
		"",
		"# Analog scaling placeholders (driver and divider not chosen): volts per amp, divider ratio.",
		"CURRENT_SENSE_V_PER_A = None",
		"BATTERY_DIVIDER_RATIO = None",
	])
	return "\n".join(lines) + "\n"


static func _svg_arc_points(radius: float, a0: float, a1: float, step_rad: float = 0.0872665) -> Array[Vector2]:
	var pts: Array[Vector2] = []
	var span := a1 - a0
	var n := maxi(1, int(ceilf(absf(span) / step_rad)))
	for i in range(n + 1):
		var a := a0 + span * (float(i) / float(n))
		pts.append(Vector2(radius * cos(a), radius * sin(a)))
	return pts


static func _dedup_ring_2d(pts: Array[Vector2], eps: float = 1e-4) -> Array[Vector2]:
	var out: Array[Vector2] = []
	for p in pts:
		var rp := Vector2(snappedf(p.x, 0.00001), snappedf(p.y, 0.00001))
		if out.is_empty() or rp.distance_to(out[out.size() - 1]) > eps:
			out.append(rp)
	if out.size() >= 2 and out[0].distance_to(out[out.size() - 1]) <= eps:
		out.pop_back()
	return out


static func _subdivide_ring_edges(pts: Array[Vector2], max_seg_mm: float = 8.0) -> Array[Vector2]:
	var out: Array[Vector2] = []
	var n := pts.size()
	for i in range(n):
		var a := pts[i]
		var b := pts[(i + 1) % n]
		var d := a.distance_to(b)
		var steps := maxi(1, int(ceilf(d / maxf(1.0, max_seg_mm))))
		for k in range(steps):
			out.append(a.lerp(b, float(k) / float(steps)))
	return _dedup_ring_2d(out)


static func _cross2d(a: Vector2, b: Vector2, c: Vector2) -> float:
	return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)


static func _point_in_poly_2d(p: Vector2, poly: Array[Vector2]) -> bool:
	var inside := false
	var n := poly.size()
	for i in range(n):
		var a := poly[i]
		var b := poly[(i + 1) % n]
		if (a.y > p.y) != (b.y > p.y):
			var x_int := a.x + (p.y - a.y) * (b.x - a.x) / (b.y - a.y)
			if p.x < x_int:
				inside = not inside
	return inside


static func _point_to_poly_dist_2d(p: Vector2, poly: Array[Vector2]) -> float:
	var best := INF
	var n := poly.size()
	for i in range(n):
		var a := poly[i]
		var b := poly[(i + 1) % n]
		var ab := b - a
		var l2 := ab.length_squared()
		var d := p.distance_to(a) if l2 <= 1e-12 else p.distance_to(a + ab * clampf((p - a).dot(ab) / l2, 0.0, 1.0))
		if d < best:
			best = d
	return best


static func build_deck_geometry(cfg: RobotConfig) -> Dictionary:
	var c := cfg if cfg != null else RobotConfig.default_config(null)
	var gates := c.evaluate_gates()
	var width_mm := c.chassis_width_in * 25.4
	var length_mm := c.chassis_length_in * 25.4
	var half_w := 0.5 * width_mm
	var half_l := 0.5 * length_mm
	var is_round: bool = (c.chassis_shape == "round")
	var half_track := 0.5 * c.track_mm
	var wheel_slot_half_l := minf(0.5 * c.wheel_diameter_mm + 5.0, half_l - 12.0)
	var wheel_slot_inner_y := half_track - 0.5 * c.wheel_width_mm - 3.0
	var has_wheel_slots := wheel_slot_inner_y < (half_w - 2.0)
	var pocket_half_w := 52.0 if (is_round and width_mm < 240.0) else 56.0
	var pocket_back_x := maxf(16.0, half_l - 86.0)
	var has_pickup := c.has_pickup

	var outer_pts: Array[Vector2] = []
	if not is_round:
		if has_pickup:
			outer_pts.append(Vector2(pocket_back_x, pocket_half_w))
			outer_pts.append(Vector2(half_l, pocket_half_w))
			outer_pts.append(Vector2(half_l, half_w))
		else:
			outer_pts.append(Vector2(half_l, 0.0))
			outer_pts.append(Vector2(half_l, half_w))
		if has_wheel_slots:
			outer_pts.append(Vector2(wheel_slot_half_l, half_w))
			outer_pts.append(Vector2(wheel_slot_half_l, wheel_slot_inner_y))
			outer_pts.append(Vector2(-wheel_slot_half_l, wheel_slot_inner_y))
			outer_pts.append(Vector2(-wheel_slot_half_l, half_w))
		outer_pts.append(Vector2(-half_l, half_w))
		outer_pts.append(Vector2(-half_l, -half_w))
		if has_wheel_slots:
			outer_pts.append(Vector2(-wheel_slot_half_l, -half_w))
			outer_pts.append(Vector2(-wheel_slot_half_l, -wheel_slot_inner_y))
			outer_pts.append(Vector2(wheel_slot_half_l, -wheel_slot_inner_y))
			outer_pts.append(Vector2(wheel_slot_half_l, -half_w))
		if has_pickup:
			outer_pts.append(Vector2(half_l, -half_w))
			outer_pts.append(Vector2(half_l, -pocket_half_w))
			outer_pts.append(Vector2(pocket_back_x, -pocket_half_w))
		else:
			outer_pts.append(Vector2(half_l, -half_w))
	else:
		var r := minf(half_l, half_w)
		var ang_p := asin(minf(0.85, pocket_half_w / maxf(1.0, r))) if has_pickup else 0.0
		var ang_wf := acos(minf(0.85, wheel_slot_half_l / maxf(1.0, r))) if has_wheel_slots else (0.5 * PI)
		if has_wheel_slots and ang_wf <= ang_p + 0.05:
			has_wheel_slots = false
		if has_pickup:
			outer_pts.append(Vector2(pocket_back_x, pocket_half_w))
			if has_wheel_slots:
				outer_pts.append_array(_svg_arc_points(r, ang_p, ang_wf))
				outer_pts.append(Vector2(wheel_slot_half_l, wheel_slot_inner_y))
				outer_pts.append(Vector2(-wheel_slot_half_l, wheel_slot_inner_y))
				outer_pts.append_array(_svg_arc_points(r, PI - ang_wf, PI + ang_wf))
				outer_pts.append(Vector2(-wheel_slot_half_l, -wheel_slot_inner_y))
				outer_pts.append(Vector2(wheel_slot_half_l, -wheel_slot_inner_y))
				outer_pts.append_array(_svg_arc_points(r, TAU - ang_wf, TAU - ang_p))
			else:
				outer_pts.append_array(_svg_arc_points(r, ang_p, TAU - ang_p))
			outer_pts.append(Vector2(pocket_back_x, -pocket_half_w))
		else:
			if has_wheel_slots:
				outer_pts.append_array(_svg_arc_points(r, 0.0, ang_wf))
				outer_pts.append(Vector2(wheel_slot_half_l, wheel_slot_inner_y))
				outer_pts.append(Vector2(-wheel_slot_half_l, wheel_slot_inner_y))
				outer_pts.append_array(_svg_arc_points(r, PI - ang_wf, PI + ang_wf))
				outer_pts.append(Vector2(-wheel_slot_half_l, -wheel_slot_inner_y))
				outer_pts.append(Vector2(wheel_slot_half_l, -wheel_slot_inner_y))
				outer_pts.append_array(_svg_arc_points(r, TAU - ang_wf, TAU))
			else:
				outer_pts.append_array(_svg_arc_points(r, 0.0, TAU))
	outer_pts = _dedup_ring_2d(outer_pts)

	var raw_holes: Array[Dictionary] = []
	var motor_hole_y := maxf(30.0, minf(wheel_slot_inner_y - 10.0, half_track - 23.75))
	for side in [-1.0, 1.0]:
		for dx in [-14.8, 0.0, 14.8]:
			raw_holes.append({"x": dx, "y": side * motor_hole_y, "d": 3.4, "kind": "motor", "label": "Motor Bracket M3"})
	var rear_caster_x := -minf(half_l - 22.0, 84.0)
	raw_holes.append({"x": rear_caster_x, "y": -7.35, "d": 2.5, "kind": "caster", "label": "Rear Caster M2"})
	raw_holes.append({"x": rear_caster_x, "y": 7.35, "d": 2.5, "kind": "caster", "label": "Rear Caster M2"})
	if has_pickup:
		var skid_z := minf(72.0, half_w - 28.0)
		var skid_x := 0.36 * length_mm
		if is_round:
			var max_skid_r := maxf(55.0, half_w - 14.0)
			skid_x = minf(0.38 * length_mm, sqrt(maxf(100.0, max_skid_r * max_skid_r - skid_z * skid_z)))
		raw_holes.append({"x": skid_x, "y": -skid_z, "d": 3.2, "kind": "skid", "label": "Front Skid/Intake M3"})
		raw_holes.append({"x": skid_x, "y": skid_z, "d": 3.2, "kind": "skid", "label": "Front Skid/Intake M3"})
	for dx_p in [-23.5, 23.5]:
		for dy_p in [-8.5, 8.5]:
			raw_holes.append({"x": -38.0 + dx_p, "y": dy_p, "d": 2.4, "kind": "pico", "label": "Pico 2 Standoff M2"})
	for bx in [-56.0, -18.0]:
		for by in [-30.0, 30.0]:
			raw_holes.append({"x": bx, "y": by, "d": 3.2, "kind": "battery", "label": "Battery Pack M3"})
	var estop_x := -minf(half_l - 38.0, 64.0)
	var estop_y := minf(half_w - 52.0, 48.0)
	raw_holes.append({"x": estop_x, "y": estop_y, "d": 16.2, "kind": "estop", "label": "E-Stop Bore"})

	# Ligament & physical tolerance validation matching export_compact_deck.py
	var holes: Array[Dictionary] = []
	var min_lig := 999.0
	var min_edge_lig := 999.0
	var min_hole_lig := 999.0
	for h in raw_holes:
		var hp := Vector2(float(h["x"]), float(h["y"]))
		var hr := 0.5 * float(h["d"])
		if not _point_in_poly_2d(hp, outer_pts):
			continue
		var edge_d := _point_to_poly_dist_2d(hp, outer_pts) - hr
		if edge_d < 2.5:
			continue
		var overlap := false
		var local_min_hole := 999.0
		for prev in holes:
			var pp := Vector2(float(prev["x"]), float(prev["y"]))
			var lig := hp.distance_to(pp) - hr - 0.5 * float(prev["d"])
			if lig < 2.0:
				overlap = true
				break
			local_min_hole = minf(local_min_hole, lig)
		if overlap:
			continue
		min_edge_lig = minf(min_edge_lig, edge_d)
		if local_min_hole < 998.0:
			min_hole_lig = minf(min_hole_lig, local_min_hole)
			min_lig = minf(min_lig, local_min_hole)
		min_lig = minf(min_lig, edge_d)
		holes.append(h)

	# Physical motor body envelopes inboard of wheel hubs (Pololu 37D etc.)
	var motor_d := c.motor_d_mm
	var motor_l := c.motor_l_mm
	var motor_bodies: Array[Dictionary] = []
	for side_s: float in [-1.0, 1.0]:
		var y_outer := side_s * (half_track - c.hub_offset_mm)
		var y_inner := side_s * (half_track - c.hub_offset_mm - motor_l)
		motor_bodies.append({
			"side": "left" if side_s > 0.0 else "right",
			"x0": -0.5 * motor_d,
			"x1": 0.5 * motor_d,
			"y0": minf(y_outer, y_inner),
			"y1": maxf(y_outer, y_inner),
			"d_mm": motor_d,
			"l_mm": motor_l,
		})

	var wheel_outside_clr := half_track - 0.5 * c.wheel_width_mm - half_w
	var wheel_slot_radial_clr := maxf(0.0, wheel_slot_half_l - 0.5 * c.wheel_diameter_mm) if has_wheel_slots else wheel_outside_clr
	var wheel_slot_lat_clr := maxf(0.0, half_track - 0.5 * c.wheel_width_mm - wheel_slot_inner_y) if has_wheel_slots else wheel_outside_clr
	var wheel_slot_min_clr := minf(wheel_slot_radial_clr, wheel_slot_lat_clr) if has_wheel_slots else wheel_outside_clr
	var motor_gap_mm := float(gates.get("motor_gap_mm", c.track_mm - 2.0 * c.hub_offset_mm - 2.0 * motor_l))
	var overall_w_mm := float(gates.get("overall_width_in", width_mm / 25.4)) * 25.4
	var overall_l_mm := float(gates.get("overall_length_in", length_mm / 25.4)) * 25.4
	var overall_h_mm := float(gates.get("overall_height_in", 0.0)) * 25.4
	var sizing_margin_mm := 254.0 - maxf(maxf(overall_w_mm, overall_l_mm), overall_h_mm)
	var edge_ok := (min_edge_lig >= 2.5 - 1e-6) if min_edge_lig < 998.0 else true
	var hole_ok := (min_hole_lig >= 2.0 - 1e-6) if min_hole_lig < 998.0 else true
	var slot_ok := (wheel_slot_min_clr >= 2.0 - 1e-6) if has_wheel_slots else (wheel_outside_clr >= -1e-6)
	var gap_ok := bool(gates.get("motor_gap_pass", motor_gap_mm >= 8.0))
	var box_ok := bool(gates.get("sizing_box_pass", sizing_margin_mm >= -1e-6))
	var tol_all_pass := edge_ok and hole_ok and slot_ok and gap_ok and box_ok
	var tolerance_checks := {
		"edge_ligament_mm": snappedf(min_edge_lig, 0.01) if min_edge_lig < 998.0 else -1.0,
		"edge_ligament_min_mm": 2.5,
		"edge_ligament_pass": edge_ok,
		"hole_ligament_mm": snappedf(min_hole_lig, 0.01) if min_hole_lig < 998.0 else -1.0,
		"hole_ligament_min_mm": 2.0,
		"hole_ligament_pass": hole_ok,
		"omitted_hole_count": maxi(0, raw_holes.size() - holes.size()),
		"wheel_slot_clearance_mm": snappedf(wheel_slot_min_clr, 0.01),
		"wheel_slot_radial_mm": snappedf(wheel_slot_radial_clr, 0.01),
		"wheel_slot_lateral_mm": snappedf(wheel_slot_lat_clr, 0.01),
		"wheel_slot_pass": slot_ok,
		"motor_gap_mm": snappedf(motor_gap_mm, 0.01),
		"motor_gap_min_mm": 8.0,
		"motor_gap_pass": gap_ok,
		"sizing_box_mm": 254.0,
		"sizing_box_margin_mm": snappedf(sizing_margin_mm, 0.01),
		"sizing_box_pass": box_ok,
		"overall_status": "PASS" if tol_all_pass else "WARN",
		"all_pass": tol_all_pass,
	}

	return {
		"config": c,
		"gates": gates,
		"outer_pts": outer_pts,
		"holes": holes,
		"thickness_mm": 5.0,
		"width_mm": width_mm,
		"length_mm": length_mm,
		"half_w": half_w,
		"half_l": half_l,
		"min_ligament_mm": min_lig,
		"min_edge_ligament_mm": min_edge_lig,
		"min_hole_ligament_mm": min_hole_lig,
		"motor_bodies": motor_bodies,
		"tolerance_checks": tolerance_checks,
		"is_round": is_round,
		"has_wheel_slots": has_wheel_slots,
		"wheel_slot_half_l": wheel_slot_half_l,
		"wheel_slot_inner_y": wheel_slot_inner_y,
		"has_pickup": has_pickup,
		"pocket_half_w": pocket_half_w,
		"pocket_back_x": pocket_back_x,
	}


static func format_deck_drill_svg(cfg: RobotConfig) -> String:
	var geom := build_deck_geometry(cfg)
	var c: RobotConfig = geom["config"] as RobotConfig
	var gates: Dictionary = geom["gates"] as Dictionary
	var outer_pts: Array[Vector2] = geom["outer_pts"]
	var holes: Array[Dictionary] = geom["holes"]
	var width_mm := float(geom["width_mm"])
	var length_mm := float(geom["length_mm"])
	var half_w := float(geom["half_w"])
	var half_l := float(geom["half_l"])

	var pad := 22.0
	var vb_x0 := -half_l - pad
	var vb_y0 := -half_w - pad - 10.0
	var vb_w := length_mm + 2.0 * pad
	var vb_h := width_mm + 2.0 * pad + 26.0
	var poly_parts: PackedStringArray = PackedStringArray()
	for pt in outer_pts:
		poly_parts.append("%.3f,%.3f" % [pt.x, -pt.y])

	var disclaimer := (
		"SYNTHETIC / UNMEASURED TEMPLATE (AI-assisted hobby/learning project) — "
		+ "verify print scale with the 100.0 mm check bar and measure physical Pololu parts with calipers before drilling."
	)
	var lines: PackedStringArray = PackedStringArray([
		"<?xml version=\"1.0\" encoding=\"UTF-8\"?>",
		"<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"%.2fmm\" height=\"%.2fmm\" viewBox=\"%.2f %.2f %.2f %.2f\">" % [vb_w, vb_h, vb_x0, vb_y0, vb_w, vb_h],
		"  <title>Arena Sim 1:1 Printable Deck Drill Template (%s, track=%.1fmm)</title>" % [c.chassis_id, c.track_mm],
		"  <rect x=\"%.2f\" y=\"%.2f\" width=\"%.2f\" height=\"%.2f\" fill=\"#ffffff\"/>" % [vb_x0, vb_y0, vb_w, vb_h],
		"  <g id=\"title_block\" font-family=\"monospace\" font-size=\"3.6\" fill=\"#111827\">",
		"    <text x=\"%.2f\" y=\"%.2f\" font-weight=\"bold\">1:1 PRINT DRILL TEMPLATE — %s (%.1fx%.1fx5.0 mm, track=%.1f mm, gap=%.1f mm)</text>" % [
			vb_x0 + 6.0, vb_y0 + 7.0, c.chassis_id, width_mm, length_mm, c.track_mm, float(gates.get("motor_gap_mm", 0.0))
		],
		"    <text x=\"%.2f\" y=\"%.2f\" font-size=\"2.9\" fill=\"#991b1b\">%s</text>" % [vb_x0 + 6.0, vb_y0 + 11.8, disclaimer],
		"  </g>",
		"  <g id=\"centerlines\" stroke=\"#9ca3af\" stroke-width=\"0.25\" stroke-dasharray=\"3,2\">",
		"    <line x1=\"%.2f\" y1=\"0\" x2=\"%.2f\" y2=\"0\"/>" % [-half_l - 8.0, half_l + 8.0],
		"    <line x1=\"0\" y1=\"%.2f\" x2=\"0\" y2=\"%.2f\"/>" % [-half_w - 8.0, half_w + 8.0],
		"  </g>",
		"  <polygon id=\"deck_outline\" points=\"%s\" fill=\"#f8fafc\" stroke=\"#0f172a\" stroke-width=\"0.5\"/>" % " ".join(poly_parts),
		"  <g id=\"drill_holes\">",
	])
	for h in holes:
		var hx := float(h["x"])
		var hy := -float(h["y"])
		var rad := 0.5 * float(h["d"])
		var ch := maxf(2.2, rad + 1.4)
		lines.append("    <circle cx=\"%.3f\" cy=\"%.3f\" r=\"%.3f\" fill=\"#ffffff\" stroke=\"#dc2626\" stroke-width=\"0.35\"/>" % [hx, hy, rad])
		lines.append("    <line x1=\"%.3f\" y1=\"%.3f\" x2=\"%.3f\" y2=\"%.3f\" stroke=\"#2563eb\" stroke-width=\"0.2\"/>" % [hx - ch, hy, hx + ch, hy])
		lines.append("    <line x1=\"%.3f\" y1=\"%.3f\" x2=\"%.3f\" y2=\"%.3f\" stroke=\"#2563eb\" stroke-width=\"0.2\"/>" % [hx, hy - ch, hx, hy + ch])
	lines.append("  </g>")
	var bar_y := half_w + 12.0
	lines.append("  <g id=\"calibration_bar_100mm\" stroke=\"#0f172a\" fill=\"#0f172a\" font-family=\"monospace\" font-size=\"3.4\">")
	lines.append("    <line x1=\"-50.000\" y1=\"%.3f\" x2=\"50.000\" y2=\"%.3f\" stroke-width=\"0.6\"/>" % [bar_y, bar_y])
	lines.append("    <line x1=\"-50.000\" y1=\"%.3f\" x2=\"-50.000\" y2=\"%.3f\" stroke-width=\"0.5\"/>" % [bar_y - 3.0, bar_y + 3.0])
	lines.append("    <line x1=\"50.000\" y1=\"%.3f\" x2=\"50.000\" y2=\"%.3f\" stroke-width=\"0.5\"/>" % [bar_y - 3.0, bar_y + 3.0])
	lines.append("    <text x=\"0\" y=\"%.3f\" text-anchor=\"middle\">100.0 mm SCALE CHECK BAR (print at 100%% / Actual Size — measure before drilling)</text>" % [bar_y + 5.5])
	lines.append("  </g>")
	lines.append("</svg>")
	return "\n".join(lines) + "\n"


static func format_pico2_wiring_svg(cfg: RobotConfig) -> String:
	var c := cfg if cfg != null else RobotConfig.default_config(null)
	var left_pins: Array = [
		["GP4", "I2C0 SDA — ToF bus / IMU (3.3V)", "#0ea5e9"],
		["GP5", "I2C0 SCL — ToF bus / IMU (3.3V)", "#0ea5e9"],
		["GP6", "Left Encoder A (5V to 3.3V level-shift!)", "#f59e0b"],
		["GP7", "Left Encoder B (5V to 3.3V level-shift!)", "#f59e0b"],
		["GP8", "Right Encoder A (5V to 3.3V level-shift!)", "#f59e0b"],
		["GP9", "Right Encoder B (5V to 3.3V level-shift!)", "#f59e0b"],
		["GP10", "Left Motor PWM (20 kHz)", "#10b981"],
		["GP11", "Left Motor DIR (+1 fwd)", "#10b981"],
		["GP12", "Right Motor PWM (20 kHz)", "#10b981"],
		["GP13", "Right Motor DIR (-1 fwd)", "#10b981"],
	]
	var right_pins: Array = [
		["GP14", "Motor Driver ENABLE (active safety gate)", "#10b981"],
		["GP15", "Motor Driver FAULT (input pull-up)", "#ef4444"],
		["GP16", "E-STOP SENSE (hardware kill monitor)", "#ef4444"],
		["GP17", "START SWITCH (5 s static arming)", "#8b5cf6"],
		["GP26", "ADC0 — Left Motor Current Sense", "#a855f7"],
		["GP27", "ADC1 — Right Motor Current Sense", "#a855f7"],
		["GP28", "ADC2 — 12V Battery Divider (max 3.3V!)", "#a855f7"],
		["VSYS", "5V Regulated Buck Input (from E-Stop bus)", "#dc2626"],
		["3V3", "3.3V Sensor Rail (ToF / Level-Shifter LV)", "#0284c7"],
		["GND", "Common Logic &amp; Power Ground Star", "#475569"],
	]
	var lines: PackedStringArray = PackedStringArray([
		"<?xml version=\"1.0\" encoding=\"UTF-8\"?>",
		"<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"960\" height=\"540\" viewBox=\"0 0 960 540\">",
		"  <title>Provisional Pico 2 (RP2350) Wiring Schematic — %s</title>" % c.chassis_id,
		"  <rect x=\"0\" y=\"0\" width=\"960\" height=\"540\" fill=\"#0b1120\"/>",
		"  <rect x=\"16\" y=\"14\" width=\"928\" height=\"62\" rx=\"8\" fill=\"#1e293b\" stroke=\"#38bdf8\" stroke-width=\"1.5\"/>",
		"  <text x=\"32\" y=\"39\" font-family=\"monospace\" font-size=\"16\" font-weight=\"bold\" fill=\"#f8fafc\">RASPBERRY PI PICO 2 (RP2350) — PROVISIONAL PIN MAP (%s, %s, track=%.1f mm)</text>" % [c.chassis_id, c.motor_id, c.track_mm],
		"  <text x=\"32\" y=\"61\" font-family=\"monospace\" font-size=\"12\" fill=\"#fca5a5\">PROVISIONAL / UNVALIDATED (matches firmware/pico2/config.py) — level-shift 5V to 3.3V on 37D encoders &amp; verify driver datasheet before energizing.</text>",
		"  <rect x=\"380\" y=\"96\" width=\"200\" height=\"390\" rx=\"10\" fill=\"#064e3b\" stroke=\"#10b981\" stroke-width=\"2.5\"/>",
		"  <rect x=\"444\" y=\"88\" width=\"72\" height=\"18\" rx=\"3\" fill=\"#94a3b8\"/>",
		"  <text x=\"480\" y=\"138\" text-anchor=\"middle\" font-family=\"monospace\" font-size=\"15\" font-weight=\"bold\" fill=\"#ecfdf5\">PICO 2</text>",
		"  <text x=\"480\" y=\"158\" text-anchor=\"middle\" font-family=\"monospace\" font-size=\"11\" fill=\"#a7f3d0\">RP2350 · 3.3V Logic</text>",
		"  <text x=\"480\" y=\"176\" text-anchor=\"middle\" font-family=\"monospace\" font-size=\"10\" fill=\"#6ee7b7\">200 Hz Ctrl / 20 kHz PWM</text>",
	])
	for i in range(left_pins.size()):
		var lp: Array = left_pins[i]
		var y := 118 + i * 36
		lines.append("  <line x1=\"340\" y1=\"%d\" x2=\"380\" y2=\"%d\" stroke=\"%s\" stroke-width=\"2.5\"/>" % [y, y, str(lp[2])])
		lines.append("  <circle cx=\"380\" cy=\"%d\" r=\"4.5\" fill=\"%s\"/>" % [y, str(lp[2])])
		lines.append("  <rect x=\"24\" y=\"%d\" width=\"316\" height=\"26\" rx=\"4\" fill=\"#111827\" stroke=\"%s\" stroke-width=\"1.2\"/>" % [y - 13, str(lp[2])])
		lines.append("  <text x=\"34\" y=\"%d\" font-family=\"monospace\" font-size=\"11\" font-weight=\"bold\" fill=\"%s\">%s</text>" % [y + 4, str(lp[2]), str(lp[0])])
		lines.append("  <text x=\"74\" y=\"%d\" font-family=\"monospace\" font-size=\"10.5\" fill=\"#e2e8f0\">%s</text>" % [y + 4, str(lp[1])])
	for i in range(right_pins.size()):
		var rp: Array = right_pins[i]
		var y := 118 + i * 36
		lines.append("  <line x1=\"580\" y1=\"%d\" x2=\"620\" y2=\"%d\" stroke=\"%s\" stroke-width=\"2.5\"/>" % [y, y, str(rp[2])])
		lines.append("  <circle cx=\"580\" cy=\"%d\" r=\"4.5\" fill=\"%s\"/>" % [y, str(rp[2])])
		lines.append("  <rect x=\"620\" y=\"%d\" width=\"316\" height=\"26\" rx=\"4\" fill=\"#111827\" stroke=\"%s\" stroke-width=\"1.2\"/>" % [y - 13, str(rp[2])])
		lines.append("  <text x=\"630\" y=\"%d\" font-family=\"monospace\" font-size=\"11\" font-weight=\"bold\" fill=\"%s\">%s</text>" % [y + 4, str(rp[2]), str(rp[0])])
		lines.append("  <text x=\"674\" y=\"%d\" font-family=\"monospace\" font-size=\"10.5\" fill=\"#e2e8f0\">%s</text>" % [y + 4, str(rp[1])])
	lines.append("  <text x=\"480\" y=\"518\" text-anchor=\"middle\" font-family=\"monospace\" font-size=\"11\" fill=\"#94a3b8\">AI-assisted hobby/learning template — does not overwrite firmware/pico2/config.py; verify continuity with wheels elevated (E02).</text>")
	lines.append("</svg>")
	return "\n".join(lines) + "\n"


static func _pt_in_tri_ccw(p: Vector2, a: Vector2, b: Vector2, c: Vector2, eps: float = 1e-7) -> bool:
	return _cross2d(a, b, p) >= -eps and _cross2d(b, c, p) >= -eps and _cross2d(c, a, p) >= -eps


static func _make_hole_ring_cw(cx: float, cy: float, radius: float, segments: int = 16) -> Array[Vector2]:
	var ring: Array[Vector2] = []
	for i in range(segments):
		var a := -TAU * float(i) / float(segments)
		ring.append(Vector2(snappedf(cx + radius * cos(a), 0.00001), snappedf(cy + radius * sin(a), 0.00001)))
	return ring


static func _bridge_holes_eberly(outer_pts: Array[Vector2], hole_rings: Array) -> Dictionary:
	var verts: Array[Vector2] = []
	verts.append_array(outer_pts)
	var merged: Array[int] = []
	for i in range(outer_pts.size()):
		merged.append(i)
	var hole_loops: Array = []
	var indexed: Array[Dictionary] = []
	for hr_v in hole_rings:
		var hr: Array[Vector2] = hr_v
		var base := verts.size()
		verts.append_array(hr)
		var h_ids: Array[int] = []
		var rm_local := 0
		var rm_x := -INF
		var rm_y := -INF
		for k in range(hr.size()):
			h_ids.append(base + k)
			if hr[k].x > rm_x or (absf(hr[k].x - rm_x) <= 1e-9 and hr[k].y > rm_y):
				rm_x = hr[k].x
				rm_y = hr[k].y
				rm_local = k
		hole_loops.append(h_ids)
		indexed.append({"rm_x": rm_x, "rm_local": rm_local, "h_ids": h_ids})

	indexed.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return float(a["rm_x"]) > float(b["rm_x"]))

	for item in indexed:
		var rm_local := int(item["rm_local"])
		var h_ids: Array[int] = item["h_ids"]
		var m_idx := h_ids[rm_local]
		var mp := verts[m_idx]
		var best_x := INF
		var best_edge := -1
		var n_m := merged.size()
		for i in range(n_m):
			var a := verts[merged[i]]
			var b := verts[merged[(i + 1) % n_m]]
			if (a.y <= mp.y and mp.y < b.y) or (b.y <= mp.y and mp.y < a.y):
				var x_hit := a.x + (mp.y - a.y) * (b.x - a.x) / (b.y - a.y)
				if x_hit >= mp.x - 1e-7 and x_hit < best_x:
					best_x = x_hit
					best_edge = i
			elif absf(a.y - mp.y) <= 1e-7 and a.x >= mp.x - 1e-7 and a.x < best_x:
				best_x = a.x
				best_edge = i

		var bridge_pos := 0
		if best_edge < 0:
			var best_d := INF
			for i in range(n_m):
				var d := verts[merged[i]].distance_to(mp)
				if d < best_d:
					best_d = d
					bridge_pos = i
		else:
			var a_pos := best_edge
			var b_pos := (best_edge + 1) % n_m
			var p_pos := a_pos if verts[merged[a_pos]].x >= verts[merged[b_pos]].x else b_pos
			var p_pt := verts[merged[p_pos]]
			var i_pt := Vector2(best_x, mp.y)
			var t0 := mp
			var t1 := i_pt
			var t2 := p_pt
			if _cross2d(t0, t1, t2) < 0.0:
				t1 = p_pt
				t2 = i_pt
			var best_pos := p_pos
			var best_ang := INF
			var best_dist := INF
			for k in range(n_m):
				var vk_id := merged[k]
				if vk_id == m_idx or vk_id == merged[p_pos]:
					continue
				var vk := verts[vk_id]
				if vk.x < mp.x - 1e-7:
					continue
				var prev_k := verts[merged[(k - 1 + n_m) % n_m]]
				var next_k := verts[merged[(k + 1) % n_m]]
				if _cross2d(prev_k, vk, next_k) >= 0.0:
					continue
				if _pt_in_tri_ccw(vk, t0, t1, t2):
					var ang := absf(atan2(vk.y - mp.y, vk.x - mp.x))
					var dist := vk.distance_to(mp)
					if ang < best_ang - 1e-7 or (absf(ang - best_ang) <= 1e-7 and dist < best_dist):
						best_ang = ang
						best_dist = dist
						best_pos = k
			bridge_pos = best_pos

		var rot_hole: Array[int] = []
		for k in range(h_ids.size()):
			rot_hole.append(h_ids[(rm_local + k) % h_ids.size()])
		var bridge_v := merged[bridge_pos]
		var next_merged: Array[int] = []
		for k in range(bridge_pos + 1):
			next_merged.append(merged[k])
		next_merged.append_array(rot_hole)
		next_merged.append(rot_hole[0])
		next_merged.append(bridge_v)
		for k in range(bridge_pos + 1, n_m):
			next_merged.append(merged[k])
		merged = next_merged

	return {"verts": verts, "merged": merged, "hole_loops": hole_loops}


static func _ear_clip_triangulate_2d(verts: Array[Vector2], loop: Array[int]) -> Array[Vector3i]:
	var poly: Array[int] = loop.duplicate()
	var tris: Array[Vector3i] = []
	var guard := poly.size() * poly.size() + 64
	while poly.size() > 3 and guard > 0:
		guard -= 1
		var ear_found := false
		var n := poly.size()
		for i in range(n):
			var i_prev := poly[(i - 1 + n) % n]
			var i_curr := poly[i]
			var i_next := poly[(i + 1) % n]
			if i_prev == i_curr or i_curr == i_next or i_prev == i_next:
				poly.remove_at(i)
				ear_found = true
				break
			var a := verts[i_prev]
			var b := verts[i_curr]
			var c := verts[i_next]
			if _cross2d(a, b, c) <= 1e-8:
				continue
			var blocked := false
			for j in range(n):
				var vj_id := poly[j]
				if vj_id == i_prev or vj_id == i_curr or vj_id == i_next:
					continue
				var vj := verts[vj_id]
				if (
					(absf(vj.x - a.x) < 1e-7 and absf(vj.y - a.y) < 1e-7)
					or (absf(vj.x - b.x) < 1e-7 and absf(vj.y - b.y) < 1e-7)
					or (absf(vj.x - c.x) < 1e-7 and absf(vj.y - c.y) < 1e-7)
				):
					continue
				if _pt_in_tri_ccw(vj, a, b, c):
					blocked = true
					break
			if not blocked:
				tris.append(Vector3i(i_prev, i_curr, i_next))
				poly.remove_at(i)
				ear_found = true
				break
		if not ear_found:
			var removed := false
			for i in range(poly.size()):
				var nn := poly.size()
				var a := verts[poly[(i - 1 + nn) % nn]]
				var b := verts[poly[i]]
				var c := verts[poly[(i + 1) % nn]]
				if absf(_cross2d(a, b, c)) <= 1e-6:
					poly.remove_at(i)
					removed = true
					break
			if not removed:
				break
	if poly.size() == 3:
		if _cross2d(verts[poly[0]], verts[poly[1]], verts[poly[2]]) > 1e-8:
			tris.append(Vector3i(poly[0], poly[1], poly[2]))
	return tris


static func _append_stl_tri(buf: StreamPeerBuffer, v0: Vector3, v1: Vector3, v2: Vector3) -> void:
	var n := (v1 - v0).cross(v2 - v0)
	var nl := n.length()
	if nl > 1e-12:
		n /= nl
	else:
		n = Vector3.ZERO
	buf.put_float(n.x)
	buf.put_float(n.y)
	buf.put_float(n.z)
	buf.put_float(v0.x)
	buf.put_float(v0.y)
	buf.put_float(v0.z)
	buf.put_float(v1.x)
	buf.put_float(v1.y)
	buf.put_float(v1.z)
	buf.put_float(v2.x)
	buf.put_float(v2.y)
	buf.put_float(v2.z)
	buf.put_u16(0)


static func _stadium_outline_ccw(half_x: float, half_y: float, corner_r: float) -> Array[Vector2]:
	var r := minf(corner_r, minf(half_x, half_y) - 0.5)
	var ix := half_x - r
	var iy := half_y - r
	var raw: Array[Vector2] = []
	var corners := [
		[ix, iy, 0.0, 0.5 * PI],
		[-ix, iy, 0.5 * PI, PI],
		[-ix, -iy, PI, 1.5 * PI],
		[ix, -iy, 1.5 * PI, TAU],
	]
	for cn in corners:
		var cx := float(cn[0])
		var cy := float(cn[1])
		var a0 := float(cn[2])
		var a1 := float(cn[3])
		for pt in _svg_arc_points(r, a0, a1, deg_to_rad(15.0)):
			raw.append(Vector2(cx + pt.x, cy + pt.y))
	return _subdivide_ring_edges(_dedup_ring_2d(raw), 8.0)


static func _build_extruded_plate_stl_bytes(
	outer_pts_raw: Array[Vector2],
	holes: Array[Dictionary],
	thickness_mm: float,
	hdr_str: String,
	hole_segments: int = 16
) -> PackedByteArray:
	var outer_pts: Array[Vector2] = _subdivide_ring_edges(outer_pts_raw, 8.0)
	var thickness := maxf(0.5, thickness_mm)

	var hole_rings: Array = []
	for h in holes:
		hole_rings.append(_make_hole_ring_cw(float(h["x"]), float(h["y"]), 0.5 * float(h["d"]), hole_segments))

	var br := _bridge_holes_eberly(outer_pts, hole_rings)
	var verts_2d: Array[Vector2] = br["verts"]
	var merged_loop: Array[int] = br["merged"]
	var hole_loops: Array = br["hole_loops"]
	var tris_2d := _ear_clip_triangulate_2d(verts_2d, merged_loop)

	var top_v: Array[Vector3] = []
	var bot_v: Array[Vector3] = []
	for p in verts_2d:
		top_v.append(Vector3(p.x, p.y, thickness))
		bot_v.append(Vector3(p.x, p.y, 0.0))

	var n_out := outer_pts.size()
	var hole_edge_count := 0
	for hl in hole_loops:
		hole_edge_count += (hl as Array).size()
	var tri_count := tris_2d.size() * 2 + n_out * 2 + hole_edge_count * 2

	var buf := StreamPeerBuffer.new()
	buf.big_endian = false
	buf.resize(84 + 50 * tri_count)
	var hdr_bytes := hdr_str.to_ascii_buffer()
	var padded := PackedByteArray()
	padded.resize(80)
	for i in range(mini(80, hdr_bytes.size())):
		padded[i] = hdr_bytes[i]
	buf.put_data(padded)
	buf.put_u32(tri_count)

	for tri in tris_2d:
		_append_stl_tri(buf, top_v[tri.x], top_v[tri.y], top_v[tri.z])
		_append_stl_tri(buf, bot_v[tri.x], bot_v[tri.z], bot_v[tri.y])
	for i in range(n_out):
		var j := (i + 1) % n_out
		_append_stl_tri(buf, bot_v[i], bot_v[j], top_v[j])
		_append_stl_tri(buf, bot_v[i], top_v[j], top_v[i])
	for hl_v in hole_loops:
		var hl: Array = hl_v
		var nh := hl.size()
		for k in range(nh):
			var a := int(hl[k])
			var b := int(hl[(k + 1) % nh])
			_append_stl_tri(buf, bot_v[a], bot_v[b], top_v[b])
			_append_stl_tri(buf, bot_v[a], top_v[b], top_v[a])
	return buf.data_array


static func build_deck_stl_bytes(cfg: RobotConfig, hole_segments: int = 16) -> PackedByteArray:
	var geom := build_deck_geometry(cfg)
	var c: RobotConfig = geom["config"] as RobotConfig
	var hdr_str := "SYNTHETIC/UNMEASURED Arena Sim deck (%s track=%.1fmm)" % [c.chassis_id, c.track_mm]
	return _build_extruded_plate_stl_bytes(
		geom["outer_pts"],
		geom["holes"],
		float(geom["thickness_mm"]),
		hdr_str,
		hole_segments
	)


static func build_deck_stl_base64(cfg: RobotConfig, hole_segments: int = 16) -> String:
	return Marshalls.raw_to_base64(build_deck_stl_bytes(cfg, hole_segments))


static func build_caster_riser_stl_bytes(cfg: RobotConfig, hole_segments: int = 16) -> PackedByteArray:
	# Parametric shaft-down Pololu 3/4 in ball-caster riser spacer (exact caster_riser_mm = 6.905 mm on 80 mm wheels).
	var c := cfg if cfg != null else RobotConfig.default_config(null)
	var wheel_r := 0.5 * c.wheel_diameter_mm
	var shaft_above_mount := 11.4
	var deck_bottom_mm := wheel_r - shaft_above_mount - 5.0
	var riser_h := maxf(1.5, snappedf(deck_bottom_mm - 16.695, 0.001))
	var outer_pts := _stadium_outline_ccw(11.0, 15.0, 6.0)
	var holes: Array[Dictionary] = [
		{"x": 0.0, "y": -7.35, "d": 2.5},
		{"x": 0.0, "y": 7.35, "d": 2.5},
	]
	var hdr_str := "SYNTHETIC/UNMEASURED Arena Sim rear caster riser (h=%.2fmm %s)" % [riser_h, c.chassis_id]
	return _build_extruded_plate_stl_bytes(outer_pts, holes, riser_h, hdr_str, hole_segments)


static func build_caster_riser_stl_base64(cfg: RobotConfig, hole_segments: int = 16) -> String:
	return Marshalls.raw_to_base64(build_caster_riser_stl_bytes(cfg, hole_segments))


static func build_scoop_bracket_stl_bytes(cfg: RobotConfig, hole_segments: int = 16) -> PackedByteArray:
	# Parametric front recessed-intake mounting saddle (5.0 mm thick, 4 x M3 holes).
	var c := cfg if cfg != null else RobotConfig.default_config(null)
	var width_mm := c.chassis_width_in * 25.4
	var is_round: bool = (c.chassis_shape == "round")
	var pocket_half_w := 52.0 if (is_round and width_mm < 240.0) else 56.0
	var half_y := maxf(46.0, pocket_half_w + 14.0)
	var outer_pts := _stadium_outline_ccw(12.0, half_y, 4.0)
	var hole_y_out := half_y - 7.0
	var hole_y_in := pocket_half_w - 14.0
	var holes: Array[Dictionary] = [
		{"x": 0.0, "y": -hole_y_out, "d": 3.4},
		{"x": 0.0, "y": hole_y_out, "d": 3.4},
		{"x": 0.0, "y": -hole_y_in, "d": 3.4},
		{"x": 0.0, "y": hole_y_in, "d": 3.4},
	]
	var hdr_str := "SYNTHETIC/UNMEASURED Arena Sim scoop mount bracket (%s w=%.1fmm)" % [c.chassis_id, 2.0 * half_y]
	return _build_extruded_plate_stl_bytes(outer_pts, holes, 5.0, hdr_str, hole_segments)


static func build_scoop_bracket_stl_base64(cfg: RobotConfig, hole_segments: int = 16) -> String:
	return Marshalls.raw_to_base64(build_scoop_bracket_stl_bytes(cfg, hole_segments))


static func verify_stl_watertight(stl_bytes: PackedByteArray) -> Dictionary:
	if stl_bytes.size() < 84:
		return {"ok": false, "watertight": false, "error": "STL buffer shorter than 84-byte header"}
	var buf := StreamPeerBuffer.new()
	buf.big_endian = false
	buf.data_array = stl_bytes
	buf.seek(80)
	var tri_count := int(buf.get_u32())
	var expected_bytes := 84 + 50 * tri_count
	if stl_bytes.size() != expected_bytes or tri_count <= 0:
		return {"ok": false, "watertight": false, "tri_count": tri_count, "error": "Byte count mismatch (%d != %d)" % [stl_bytes.size(), expected_bytes]}

	var directed := {}
	var vol6 := 0.0
	for _t in range(tri_count):
		buf.get_float(); buf.get_float(); buf.get_float()
		var v0 := Vector3(buf.get_float(), buf.get_float(), buf.get_float())
		var v1 := Vector3(buf.get_float(), buf.get_float(), buf.get_float())
		var v2 := Vector3(buf.get_float(), buf.get_float(), buf.get_float())
		buf.get_u16()
		vol6 += v0.dot(v1.cross(v2))
		var q0 := "%d,%d,%d" % [int(roundf(v0.x * 1000.0)), int(roundf(v0.y * 1000.0)), int(roundf(v0.z * 1000.0))]
		var q1 := "%d,%d,%d" % [int(roundf(v1.x * 1000.0)), int(roundf(v1.y * 1000.0)), int(roundf(v1.z * 1000.0))]
		var q2 := "%d,%d,%d" % [int(roundf(v2.x * 1000.0)), int(roundf(v2.y * 1000.0)), int(roundf(v2.z * 1000.0))]
		for e in [[q0, q1], [q1, q2], [q2, q0]]:
			var key := "%s>%s" % [e[0], e[1]]
			directed[key] = int(directed.get(key, 0)) + 1

	var boundary := 0
	var non_manifold := 0
	for k in directed.keys():
		var cnt := int(directed[k])
		if cnt != 1:
			non_manifold += 1
		var parts := str(k).split(">")
		var rev := "%s>%s" % [parts[1], parts[0]]
		if int(directed.get(rev, 0)) != 1:
			boundary += 1

	var vol := vol6 / 6.0
	var is_wt := (boundary == 0 and non_manifold == 0 and vol > 0.0)
	return {
		"ok": is_wt,
		"watertight": is_wt,
		"tri_count": tri_count,
		"byte_length": stl_bytes.size(),
		"boundary_edges": boundary,
		"non_manifold_edges": non_manifold,
		"volume_mm3": snappedf(vol, 0.1),
	}


const FABRICATION_ZIP_FILENAMES: Array[String] = [
	"deck.stl",
	"rear_caster_riser.stl",
	"scoop_mount_bracket.stl",
	"deck_drill_template.svg",
	"pico2_wiring_pinout.svg",
	"deck_2d.dxf",
	"compact_deck_fit_report.json",
	"config_sim_export.py",
	"pico2_bench_checklist.md",
]


static func format_deck_dxf_r12(cfg: RobotConfig) -> String:
	var geom := build_deck_geometry(cfg)
	var outer_pts: Array[Vector2] = geom["outer_pts"]
	var holes: Array[Dictionary] = geom["holes"]
	var lines: PackedStringArray = PackedStringArray([
		"0", "SECTION",
		"2", "HEADER",
		"9", "$INSUNITS", "70", "4",
		"0", "ENDSEC",
		"0", "SECTION",
		"2", "ENTITIES",
		"0", "POLYLINE",
		"8", "OUTLINE",
		"66", "1",
		"70", "1",
	])
	for pt in outer_pts:
		lines.append("0"); lines.append("VERTEX")
		lines.append("8"); lines.append("OUTLINE")
		lines.append("10"); lines.append("%.4f" % pt.x)
		lines.append("20"); lines.append("%.4f" % pt.y)
		lines.append("30"); lines.append("0.0")
	lines.append("0"); lines.append("SEQEND")
	lines.append("8"); lines.append("OUTLINE")
	for h in holes:
		lines.append("0"); lines.append("CIRCLE")
		lines.append("8"); lines.append("HOLES")
		lines.append("10"); lines.append("%.4f" % float(h["x"]))
		lines.append("20"); lines.append("%.4f" % float(h["y"]))
		lines.append("30"); lines.append("0.0")
		lines.append("40"); lines.append("%.4f" % (0.5 * float(h["d"])))
	lines.append("0"); lines.append("ENDSEC")
	lines.append("0"); lines.append("EOF")
	return "\n".join(lines) + "\n"


static func build_deck_fit_report_dict(cfg: RobotConfig) -> Dictionary:
	var geom := build_deck_geometry(cfg)
	var c: RobotConfig = geom["config"] as RobotConfig
	var gates: Dictionary = geom["gates"] as Dictionary
	var width_mm := float(geom["width_mm"])
	var length_mm := float(geom["length_mm"])
	var thickness_mm := float(geom["thickness_mm"])
	var min_lig := float(geom["min_ligament_mm"])
	var wheel_r := 0.5 * c.wheel_diameter_mm
	var shaft_above_mount := 11.4
	var deck_top_mm := wheel_r - shaft_above_mount
	var deck_bottom_mm := deck_top_mm - thickness_mm
	var caster_riser_mm := deck_bottom_mm - 16.695
	var overall_w_mm := maxf(width_mm, c.track_mm + c.wheel_width_mm)
	var overall_w_in := overall_w_mm / 25.4
	var overall_l_in := length_mm / 25.4
	var overall_h_in := maxf(c.mechanism_height_in, c.sensor_height_in)
	var sizing_box_pass := bool(gates.get("sizing_box_pass", true))
	var motor_gap_mm := float(gates.get("motor_gap_mm", 0.0))
	var motor_gap_pass := bool(gates.get("motor_gap_pass", false))
	var riser_pass := caster_riser_mm > 0.0
	var ligament_pass := min_lig >= 4.0 - 1e-6

	var hole_rows: Array[Dictionary] = []
	for h in (geom["holes"] as Array):
		var hd: Dictionary = h as Dictionary
		hole_rows.append({
			"x_mm": snappedf(float(hd["x"]), 0.001),
			"y_mm": snappedf(float(hd["y"]), 0.001),
			"diameter_mm": snappedf(float(hd["d"]), 0.01),
		})

	var checks: Array[Dictionary] = [
		{"id": "sizing-box-10in", "value_in": snappedf(maxf(maxf(overall_w_in, overall_l_in), overall_h_in), 0.001), "limit": "<= 10.0 in", "pass": sizing_box_pass},
		{"id": "motor-body-gap", "value_mm": snappedf(motor_gap_mm, 0.01), "limit": ">= 8.0 mm", "pass": motor_gap_pass},
		{"id": "caster-riser-positive", "value_mm": snappedf(caster_riser_mm, 0.001), "limit": "> 0.0 mm", "pass": riser_pass},
		{"id": "hole-ligament-min", "value_mm": snappedf(min_lig, 0.01), "limit": ">= 4.0 mm", "pass": ligament_pass},
	]
	var all_pass := sizing_box_pass and motor_gap_pass and riser_pass and ligament_pass
	return {
		"schema": "arena-sim/compact-deck-fit/1",
		"disclaimer": "SYNTHETIC / UNMEASURED TEMPLATE (AI-assisted hobby/learning project) — verify print scale with the 100.0 mm check bar and measure physical Pololu parts with calipers before cutting or drilling.",
		"chassis_id": c.chassis_id,
		"chassis_shape": c.chassis_shape,
		"mechanism_id": c.mechanism_id,
		"deck": {
			"width_mm": snappedf(width_mm, 0.01),
			"length_mm": snappedf(length_mm, 0.01),
			"thickness_mm": thickness_mm,
			"top_above_floor_mm": snappedf(deck_top_mm, 0.01),
			"bottom_above_floor_mm": snappedf(deck_bottom_mm, 0.01),
		},
		"stack": {
			"wheel_diameter_mm": snappedf(c.wheel_diameter_mm, 0.01),
			"wheel_radius_mm": snappedf(wheel_r, 0.01),
			"shaft_above_mount_mm": shaft_above_mount,
			"caster_riser_mm": snappedf(caster_riser_mm, 0.001),
		},
		"lateral": {
			"track_mm": snappedf(c.track_mm, 0.01),
			"overall_width_mm": snappedf(overall_w_mm, 0.01),
			"overall_width_in": snappedf(overall_w_in, 0.001),
			"overall_length_in": snappedf(overall_l_in, 0.001),
			"motor_gap_mm": snappedf(motor_gap_mm, 0.01),
		},
		"hole_count": hole_rows.size(),
		"holes": hole_rows,
		"checks": checks,
		"all_checks_pass": all_pass,
	}


static func format_deck_fit_report_json(cfg: RobotConfig) -> String:
	return JSON.stringify(build_deck_fit_report_dict(cfg), "  ") + "\n"


static func format_pico2_bench_checklist_md(cfg: RobotConfig) -> String:
	var rep := build_deck_fit_report_dict(cfg)
	var c := cfg if cfg != null else RobotConfig.default_config(null)
	var lines: PackedStringArray = PackedStringArray([
		"# Pico 2 (RP2350) & Compact Deck Bench Bring-Up Checklist",
		"",
		"> **UNMEASURED / AI-ASSISTED HOBBY & LEARNING TEMPLATE:** All dimensions, STLs, DXF, and firmware starting values in this bundle are generated from published Pololu specs and synthetic simulation parameters — not physically measured or competition-qualified hardware. Measure actual parts with calipers before cutting or energizing.",
		"",
		"## 1. Active Robot Geometry (`%s`)" % c.chassis_id,
		"- **Deck:** `%.1f x %.1f x 5.0 mm` (`%s`, mechanism `%s`)" % [float(rep["deck"]["width_mm"]), float(rep["deck"]["length_mm"]), c.chassis_shape, c.mechanism_id],
		"- **Track & Wheel:** `track = %.1f mm`, `wheel_d = %.1f mm`, `motor_gap = %.2f mm`" % [c.track_mm, c.wheel_diameter_mm, float(rep["lateral"]["motor_gap_mm"])],
		"- **Shaft-Down Stack-Up:** Deck top `%.2f mm`, bottom `%.2f mm`, rear ball-caster riser `%.3f mm` (`rear_caster_riser.stl`)" % [float(rep["deck"]["top_above_floor_mm"]), float(rep["deck"]["bottom_above_floor_mm"]), float(rep["stack"]["caster_riser_mm"])],
		"- **All Geometry Fit Checks Pass:** `%s`" % ("true" if bool(rep["all_checks_pass"]) else "false"),
		"",
		"## 2. Print & Caliper Verification (Before Drilling)",
		"- [ ] Print `deck_drill_template.svg` at **100% / Actual Size** and measure the **100.0 mm check bar** with calipers.",
		"- [ ] Dry-fit Pololu #1995 brackets, rear 3/4 in ball caster + `rear_caster_riser.stl`, and `scoop_mount_bracket.stl`.",
		"- [ ] Verify final assembled robot fits cleanly inside the **10.0 x 10.0 x 10.0 in** sizing box.",
		"",
		"## 3. E02 Wheels-Elevated Bench Bring-Up (`pico2_wiring_pinout.svg`)",
		"- [ ] Confirm **5V -> 3.3V level shifting** on Pololu 37D quadrature encoder outputs (`GP6-GP9`) before connecting to Pico 2!",
		"- [ ] Confirm `12V` battery divider on `GP28` never exceeds `3.3V`.",
		"- [ ] Elevate drive wheels off the bench and test hardware E-Stop (`GP16`) cuts motor power immediately.",
		"- [ ] Compare `config_sim_export.py` side-by-side with `firmware/pico2/config.py` (never blindly overwrite).",
		"",
		"## 4. E03 Motor Identification & Floor Calibration",
		"- [ ] Run `tools/bench/fit_motor.py` on wheel-elevated step response logs to produce `motor-calibration/v1` JSON.",
		"- [ ] Measure physical `wheel_diameter_mm`, `track_mm`, `surface_mu`, and battery sag under load, then import back into Arena Sim (`Swap Parts` -> `Workbench Calibration Overrides` or `Save & RL` -> `Import Bench JSON`).",
	])
	return "\n".join(lines) + "\n"


static func _crc32_bytes(data: PackedByteArray) -> int:
	var table: PackedInt64Array = PackedInt64Array()
	table.resize(256)
	for i in range(256):
		var c: int = i
		for _b in range(8):
			if (c & 1) != 0:
				c = ((c >> 1) ^ 0xEDB88320) & 0xFFFFFFFF
			else:
				c = (c >> 1) & 0xFFFFFFFF
		table[i] = c
	var crc: int = 0xFFFFFFFF
	for b in data:
		crc = (table[(crc ^ int(b)) & 0xFF] ^ (crc >> 8)) & 0xFFFFFFFF
	return (crc ^ 0xFFFFFFFF) & 0xFFFFFFFF


static func build_zip_bytes(entries: Array[Dictionary]) -> PackedByteArray:
	# Pure-GDScript uncompressed (STORE, method=0) PKZIP builder with IEEE 802.3 CRC-32
	var out := StreamPeerBuffer.new()
	out.big_endian = false
	var cd_records: Array[Dictionary] = []
	var dos_time: int = 0
	var dos_date: int = (46 << 9) | (12 << 5) | 6  # 2026-12-06

	for entry in entries:
		var fname := str(entry.get("name", "file.bin"))
		var name_bytes := fname.to_utf8_buffer()
		var raw_v: Variant = entry.get("bytes", PackedByteArray())
		var data: PackedByteArray = (raw_v as PackedByteArray) if (raw_v is PackedByteArray) else str(raw_v).to_utf8_buffer()
		var crc := _crc32_bytes(data)
		var local_off := out.get_position()

		out.put_u32(0x04034B50)  # Local file header signature
		out.put_u16(20)          # Version needed to extract (2.0)
		out.put_u16(0)           # General purpose bit flag
		out.put_u16(0)           # Compression method: 0 = STORE
		out.put_u16(dos_time)
		out.put_u16(dos_date)
		out.put_u32(crc)
		out.put_u32(data.size())
		out.put_u32(data.size())
		out.put_u16(name_bytes.size())
		out.put_u16(0)           # Extra field length
		out.put_data(name_bytes)
		if data.size() > 0:
			out.put_data(data)

		cd_records.append({
			"name_bytes": name_bytes,
			"crc": crc,
			"size": data.size(),
			"offset": local_off,
		})

	var cd_offset := out.get_position()
	for rec in cd_records:
		var nb: PackedByteArray = rec["name_bytes"]
		var sz := int(rec["size"])
		out.put_u32(0x02014B50)  # Central directory header signature
		out.put_u16(20)          # Version made by
		out.put_u16(20)          # Version needed
		out.put_u16(0)           # Flags
		out.put_u16(0)           # STORE
		out.put_u16(dos_time)
		out.put_u16(dos_date)
		out.put_u32(int(rec["crc"]))
		out.put_u32(sz)
		out.put_u32(sz)
		out.put_u16(nb.size())
		out.put_u16(0)           # Extra length
		out.put_u16(0)           # File comment length
		out.put_u16(0)           # Disk number start
		out.put_u16(0)           # Internal file attributes
		out.put_u32(0)           # External file attributes
		out.put_u32(int(rec["offset"]))
		out.put_data(nb)

	var cd_size := out.get_position() - cd_offset
	out.put_u32(0x06054B50)      # End of central directory signature
	out.put_u16(0)               # Number of this disk
	out.put_u16(0)               # Disk with start of central directory
	out.put_u16(cd_records.size())
	out.put_u16(cd_records.size())
	out.put_u32(cd_size)
	out.put_u32(cd_offset)
	out.put_u16(0)               # ZIP file comment length
	return out.data_array


static func build_fabrication_zip_bytes(
	cfg: RobotConfig,
	noise_profile_id: String = "nominal",
	catalog_sha256: String = ""
) -> PackedByteArray:
	var c := cfg if cfg != null else RobotConfig.default_config(null)
	var entries: Array[Dictionary] = [
		{"name": "deck.stl", "bytes": build_deck_stl_bytes(c)},
		{"name": "rear_caster_riser.stl", "bytes": build_caster_riser_stl_bytes(c)},
		{"name": "scoop_mount_bracket.stl", "bytes": build_scoop_bracket_stl_bytes(c)},
		{"name": "deck_drill_template.svg", "bytes": format_deck_drill_svg(c).to_utf8_buffer()},
		{"name": "pico2_wiring_pinout.svg", "bytes": format_pico2_wiring_svg(c).to_utf8_buffer()},
		{"name": "deck_2d.dxf", "bytes": format_deck_dxf_r12(c).to_utf8_buffer()},
		{"name": "compact_deck_fit_report.json", "bytes": format_deck_fit_report_json(c).to_utf8_buffer()},
		{"name": "config_sim_export.py", "bytes": format_pico2_config_py(c, noise_profile_id, catalog_sha256).to_utf8_buffer()},
		{"name": "pico2_bench_checklist.md", "bytes": format_pico2_bench_checklist_md(c).to_utf8_buffer()},
	]
	return build_zip_bytes(entries)


static func build_fabrication_zip_base64(
	cfg: RobotConfig,
	noise_profile_id: String = "nominal",
	catalog_sha256: String = ""
) -> String:
	return Marshalls.raw_to_base64(build_fabrication_zip_bytes(cfg, noise_profile_id, catalog_sha256))


static func list_zip_entries(zip_bytes: PackedByteArray) -> Array[String]:
	var names: Array[String] = []
	if zip_bytes.size() < 22:
		return names
	var buf := StreamPeerBuffer.new()
	buf.big_endian = false
	buf.data_array = zip_bytes
	# Scan backwards for End of Central Directory (0x06054B50)
	var eocd := -1
	var start_scan := maxi(0, zip_bytes.size() - 65557)
	for pos in range(zip_bytes.size() - 22, start_scan - 1, -1):
		if zip_bytes[pos] == 0x50 and zip_bytes[pos + 1] == 0x4B and zip_bytes[pos + 2] == 0x05 and zip_bytes[pos + 3] == 0x06:
			eocd = pos
			break
	if eocd < 0:
		return names
	buf.seek(eocd + 10)
	var total_entries := int(buf.get_u16())
	var _cd_size := int(buf.get_u32())
	var cd_offset := int(buf.get_u32())
	if cd_offset < 0 or cd_offset >= zip_bytes.size():
		return names
	buf.seek(cd_offset)
	for _i in range(total_entries):
		if buf.get_position() + 46 > zip_bytes.size():
			break
		if int(buf.get_u32()) != 0x02014B50:
			break
		buf.seek(buf.get_position() + 24)
		var name_len := int(buf.get_u16())
		var extra_len := int(buf.get_u16())
		var cmt_len := int(buf.get_u16())
		buf.seek(buf.get_position() + 12)
		var res := buf.get_data(name_len)
		if int(res[0]) == OK and res[1] is PackedByteArray:
			names.append((res[1] as PackedByteArray).get_string_from_utf8())
		buf.seek(buf.get_position() + extra_len + cmt_len)
	return names
