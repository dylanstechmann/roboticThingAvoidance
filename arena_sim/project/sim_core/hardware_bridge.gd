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
