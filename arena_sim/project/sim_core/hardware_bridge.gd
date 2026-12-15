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
	if c.has_asymmetric_motor_calibration():
		var lr_exp := _resolve_lr_motor_cal(c, {})
		payload["motor_calibration"] = {
			"schema": MOTOR_CALIBRATION_SCHEMA,
			"left": {
				"k_rpm_per_duty": lr_exp["k_rpm_per_duty_l"],
				"deadband_duty": lr_exp["deadband_duty_l"],
				"tau_s": lr_exp["tau_s_l"],
			},
			"right": {
				"k_rpm_per_duty": lr_exp["k_rpm_per_duty_r"],
				"deadband_duty": lr_exp["deadband_duty_r"],
				"tau_s": lr_exp["tau_s_r"],
			},
		}
	return JSON.stringify(payload, "  ")


static func parse_caliper_or_bench_json(json_text: String, current_cfg: RobotConfig = null) -> Dictionary:
	var cleaned := json_text.strip_edges()
	if cleaned.is_empty():
		return {"ok": false, "error": "Bench/caliper JSON text cannot be empty"}

	var json := JSON.new()
	if json.parse(cleaned) != OK:
		return {
			"ok": false,
			"error": "Invalid bench JSON at line %d: %s" % [json.get_error_line(), json.get_error_message()],
		}

	var parsed_data: Variant = json.data
	if not (parsed_data is Dictionary or parsed_data is Array):
		return {
			"ok": false,
			"error": "Bench/caliper JSON root must be a JSON object or paired motor-calibration/v1 array",
		}

	var schema_str := ""
	var robot_patch: Dictionary = {}
	var obstacle_size: Variant = null
	var applied_notes: Array[String] = []
	var motor_cal: Dictionary = {}

	if parsed_data is Array:
		schema_str = MOTOR_CALIBRATION_SCHEMA
		var m_arr_res := _parse_motor_calibration_payload(parsed_data)
		if not bool(m_arr_res.get("ok", false)):
			return m_arr_res
		robot_patch = (m_arr_res["robot_patch"] as Dictionary).duplicate(true)
		motor_cal = (m_arr_res["motor_calibration"] as Dictionary).duplicate(true)
		applied_notes.append(str(m_arr_res["summary"]))
	else:
		var root: Dictionary = parsed_data as Dictionary
		schema_str = str(root.get("schema", "")).strip_edges()
		if schema_str.is_empty() and (root.has("left") or root.has("right")):
			schema_str = MOTOR_CALIBRATION_SCHEMA

		if schema_str == MOTOR_CALIBRATION_SCHEMA:
			var m_res := _parse_motor_calibration_payload(root)
			if not bool(m_res.get("ok", false)):
				return m_res
			robot_patch = (m_res["robot_patch"] as Dictionary).duplicate(true)
			motor_cal = (m_res["motor_calibration"] as Dictionary).duplicate(true)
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
				var mc_raw: Variant = root["motor_calibration"]
				if not (mc_raw is Dictionary or mc_raw is Array):
					return {"ok": false, "error": "'motor_calibration' must be a JSON object or [left, right] array"}
				var mc_res := _parse_motor_calibration_payload(mc_raw)
				if not bool(mc_res.get("ok", false)):
					return mc_res
				var mp: Dictionary = mc_res["robot_patch"] as Dictionary
				for mk in mp.keys():
					robot_patch[mk] = mp[mk]
				motor_cal = (mc_res["motor_calibration"] as Dictionary).duplicate(true)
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
		"motor_calibration": motor_cal,
		"obstacle_size_in": obstacle_size,
		"summary": ", ".join(applied_notes),
	}


static func _parse_motor_calibration_single(d: Dictionary, default_side: String = "bench") -> Dictionary:
	if d.has("schema"):
		var s := str(d.get("schema", "")).strip_edges()
		if not s.is_empty() and s != MOTOR_CALIBRATION_SCHEMA:
			return {"ok": false, "error": "Expected motor-calibration/v1 entry (got '%s')" % s}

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

	var tau_s: Variant = null
	if d.has("tau_s") and d["tau_s"] != null:
		if not _is_finite_num(d["tau_s"]):
			return {"ok": false, "error": "tau_s must be finite or null"}
		var tv := float(d["tau_s"])
		if tv < 0.0 or tv > 10.0:
			return {"ok": false, "error": "tau_s out of plausible range [0.0, 10.0] s"}
		tau_s = snappedf(tv, 0.0001)

	var rms_res: Variant = null
	if d.has("rms_residual_rpm") and d["rms_residual_rpm"] != null:
		if not _is_finite_num(d["rms_residual_rpm"]):
			return {"ok": false, "error": "rms_residual_rpm must be finite or null"}
		var rv := float(d["rms_residual_rpm"])
		if rv < 0.0 or rv > 2000.0:
			return {"ok": false, "error": "rms_residual_rpm out of plausible range [0.0, 2000.0] RPM"}
		rms_res = snappedf(rv, 0.001)

	var bus_v: Variant = null
	if d.has("bus_voltage_v") and d["bus_voltage_v"] != null and _is_finite_num(d["bus_voltage_v"]):
		var bv := float(d["bus_voltage_v"])
		if bv > 1.0 and bv <= 48.0:
			bus_v = snappedf(bv, 0.05)

	var side_str := str(d.get("side", default_side)).strip_edges().to_lower()
	if side_str.is_empty():
		side_str = default_side
	var eff_rpm := clampf(k_rpm * (1.0 - maxf(0.0, deadband)), 10.0, 5000.0)
	return {
		"ok": true,
		"side": side_str,
		"k_rpm_per_duty": snappedf(k_rpm, 0.001),
		"deadband_duty": snappedf(deadband, 0.0001),
		"tau_s": tau_s,
		"rms_residual_rpm": rms_res,
		"eff_rpm": snappedf(eff_rpm, 0.1),
		"bus_voltage_v": bus_v,
	}


static func _parse_motor_calibration_payload(payload: Variant) -> Dictionary:
	var sides: Dictionary = {}
	var is_paired := false

	if payload is Array:
		var arr := payload as Array
		if arr.is_empty():
			return {"ok": false, "error": "Paired motor-calibration/v1 array cannot be empty"}
		for idx in range(arr.size()):
			var item: Variant = arr[idx]
			if not (item is Dictionary):
				return {"ok": false, "error": "motor-calibration/v1 array element %d must be a JSON object" % idx}
			var def_side := "left" if idx == 0 else ("right" if idx == 1 else "bench")
			var parsed := _parse_motor_calibration_single(item as Dictionary, def_side)
			if not bool(parsed.get("ok", false)):
				return parsed
			var sname := str(parsed["side"])
			if not (sname in ["left", "right"]):
				sname = def_side
			sides[sname] = parsed
		is_paired = sides.has("left") or sides.has("right")
	elif payload is Dictionary:
		var d := payload as Dictionary
		if d.has("left") or d.has("right"):
			is_paired = true
			for sname in ["left", "right"]:
				if d.has(sname):
					if not (d[sname] is Dictionary):
						return {"ok": false, "error": "motor-calibration/v1 '%s' entry must be a JSON object" % sname}
					var parsed_s := _parse_motor_calibration_single(d[sname] as Dictionary, sname)
					if not bool(parsed_s.get("ok", false)):
						return parsed_s
					parsed_s["side"] = sname
					sides[sname] = parsed_s
		else:
			var parsed_one := _parse_motor_calibration_single(d, "bench")
			if not bool(parsed_one.get("ok", false)):
				return parsed_one
			var one_side := str(parsed_one["side"])
			sides[one_side] = parsed_one
			is_paired = (one_side in ["left", "right"])
	else:
		return {"ok": false, "error": "Unsupported motor-calibration/v1 payload"}

	if sides.is_empty():
		return {"ok": false, "error": "motor-calibration/v1 payload contains no valid side entries"}

	var eff_sum := 0.0
	var eff_cnt := 0
	var bus_v_sum := 0.0
	var bus_v_cnt := 0
	for sk in sides.keys():
		var sd: Dictionary = sides[sk] as Dictionary
		eff_sum += float(sd["eff_rpm"])
		eff_cnt += 1
		if sd["bus_voltage_v"] != null:
			bus_v_sum += float(sd["bus_voltage_v"])
			bus_v_cnt += 1

	var fallback_side: Dictionary = sides.values()[0] as Dictionary
	var left_cal: Dictionary = (sides.get("left", fallback_side) as Dictionary).duplicate(true)
	var right_cal: Dictionary = (sides.get("right", fallback_side) as Dictionary).duplicate(true)

	var mean_eff := clampf(eff_sum / float(maxi(1, eff_cnt)), 10.0, 5000.0)
	var patch: Dictionary = {
		"motor_id": "custom",
		"motor_no_load_rpm": snappedf(mean_eff, 0.1),
	}
	if bus_v_cnt > 0:
		patch["source_voltage_v"] = snappedf(bus_v_sum / float(bus_v_cnt), 0.05)

	var lr_cfg_patch: Dictionary = {
		"k_rpm_per_duty_l": snappedf(float(left_cal["k_rpm_per_duty"]), 0.001),
		"k_rpm_per_duty_r": snappedf(float(right_cal["k_rpm_per_duty"]), 0.001),
		"deadband_duty_l": snappedf(float(left_cal["deadband_duty"]), 0.0001),
		"deadband_duty_r": snappedf(float(right_cal["deadband_duty"]), 0.0001),
		"tau_s_l": snappedf(float(left_cal["tau_s"]), 0.0001) if left_cal["tau_s"] != null else 0.0,
		"tau_s_r": snappedf(float(right_cal["tau_s"]), 0.0001) if right_cal["tau_s"] != null else 0.0,
	}

	var hw_patch: Dictionary = {
		"is_nominal": false,
		"k_rpm_per_duty_l": float(left_cal["k_rpm_per_duty"]),
		"k_rpm_per_duty_r": float(right_cal["k_rpm_per_duty"]),
		"deadband_duty_l": maxf(0.0, float(left_cal["deadband_duty"])),
		"deadband_duty_r": maxf(0.0, float(right_cal["deadband_duty"])),
		"tau_s_l": float(left_cal["tau_s"]) if left_cal["tau_s"] != null else 0.0,
		"tau_s_r": float(right_cal["tau_s"]) if right_cal["tau_s"] != null else 0.0,
		"rms_residual_rpm_l": left_cal["rms_residual_rpm"],
		"rms_residual_rpm_r": right_cal["rms_residual_rpm"],
	}

	var motor_cal := {
		"schema": MOTOR_CALIBRATION_SCHEMA,
		"paired": is_paired,
		"sides": sides,
		"left": left_cal,
		"right": right_cal,
		"k_rpm_per_duty_l": float(left_cal["k_rpm_per_duty"]),
		"k_rpm_per_duty_r": float(right_cal["k_rpm_per_duty"]),
		"deadband_duty_l": float(left_cal["deadband_duty"]),
		"deadband_duty_r": float(right_cal["deadband_duty"]),
		"tau_s_l": left_cal["tau_s"],
		"tau_s_r": right_cal["tau_s"],
		"rms_residual_rpm_l": left_cal["rms_residual_rpm"],
		"rms_residual_rpm_r": right_cal["rms_residual_rpm"],
		"hardware_noise_patch": hw_patch,
		"robot_config_patch": lr_cfg_patch,
	}

	var summary := ""
	if sides.has("left") and sides.has("right"):
		summary = "fit_motor(L/R): L=%.1f RPM (k=%.1f, db=%.3f) / R=%.1f RPM (k=%.1f, db=%.3f)" % [
			float(left_cal["eff_rpm"]), float(left_cal["k_rpm_per_duty"]), float(left_cal["deadband_duty"]),
			float(right_cal["eff_rpm"]), float(right_cal["k_rpm_per_duty"]), float(right_cal["deadband_duty"]),
		]
	else:
		var only_key := str(sides.keys()[0])
		var only_d: Dictionary = sides[only_key] as Dictionary
		summary = "fit_motor(%s): %.1f RPM (k=%.1f, db=%.3f)" % [
			only_key, float(only_d["eff_rpm"]), float(only_d["k_rpm_per_duty"]), float(only_d["deadband_duty"])
		]

	return {
		"ok": true,
		"robot_patch": patch,
		"motor_calibration": motor_cal,
		"summary": summary,
	}


static func _parse_motor_calibration_v1(d: Dictionary) -> Dictionary:
	return _parse_motor_calibration_payload(d)


static func _resolve_lr_motor_cal(cfg: RobotConfig, motor_cal: Dictionary) -> Dictionary:
	var c := cfg if cfg != null else RobotConfig.default_config(null)
	var base_rpm := c.motor_no_load_rpm
	var src: Dictionary = motor_cal
	if src.has("motor_calibration") and (src["motor_calibration"] is Dictionary):
		src = src["motor_calibration"] as Dictionary
	var has_cal := false
	var k_l := base_rpm
	var k_r := base_rpm
	var db_l := 0.0
	var db_r := 0.0
	var tau_l: Variant = null
	var tau_r: Variant = null
	var rms_l: Variant = null
	var rms_r: Variant = null

	if c.k_rpm_per_duty_l > 0.0:
		k_l = c.k_rpm_per_duty_l
		has_cal = true
	if c.k_rpm_per_duty_r > 0.0:
		k_r = c.k_rpm_per_duty_r
		has_cal = true
	if absf(c.deadband_duty_l) > 1e-9:
		db_l = c.deadband_duty_l
		has_cal = true
	if absf(c.deadband_duty_r) > 1e-9:
		db_r = c.deadband_duty_r
		has_cal = true
	if c.tau_s_l > 0.0:
		tau_l = c.tau_s_l
		has_cal = true
	if c.tau_s_r > 0.0:
		tau_r = c.tau_s_r
		has_cal = true

	if src.has("left") and (src["left"] is Dictionary):
		var ld := src["left"] as Dictionary
		if _is_finite_num(ld.get("k_rpm_per_duty", null)) and float(ld["k_rpm_per_duty"]) > 0.0:
			k_l = float(ld["k_rpm_per_duty"])
			has_cal = true
		if _is_finite_num(ld.get("deadband_duty", null)):
			db_l = float(ld["deadband_duty"])
		if ld.get("tau_s", null) != null and _is_finite_num(ld["tau_s"]):
			tau_l = float(ld["tau_s"])
		if ld.get("rms_residual_rpm", null) != null and _is_finite_num(ld["rms_residual_rpm"]):
			rms_l = float(ld["rms_residual_rpm"])
	if src.has("right") and (src["right"] is Dictionary):
		var rd := src["right"] as Dictionary
		if _is_finite_num(rd.get("k_rpm_per_duty", null)) and float(rd["k_rpm_per_duty"]) > 0.0:
			k_r = float(rd["k_rpm_per_duty"])
			has_cal = true
		if _is_finite_num(rd.get("deadband_duty", null)):
			db_r = float(rd["deadband_duty"])
		if rd.get("tau_s", null) != null and _is_finite_num(rd["tau_s"]):
			tau_r = float(rd["tau_s"])
		if rd.get("rms_residual_rpm", null) != null and _is_finite_num(rd["rms_residual_rpm"]):
			rms_r = float(rd["rms_residual_rpm"])

	if _is_finite_num(src.get("k_rpm_per_duty_l", null)) and float(src["k_rpm_per_duty_l"]) > 0.0:
		k_l = float(src["k_rpm_per_duty_l"])
		has_cal = true
	if _is_finite_num(src.get("k_rpm_per_duty_r", null)) and float(src["k_rpm_per_duty_r"]) > 0.0:
		k_r = float(src["k_rpm_per_duty_r"])
		has_cal = true
	if _is_finite_num(src.get("deadband_duty_l", null)):
		db_l = float(src["deadband_duty_l"])
	if _is_finite_num(src.get("deadband_duty_r", null)):
		db_r = float(src["deadband_duty_r"])
	if src.get("tau_s_l", null) != null and _is_finite_num(src["tau_s_l"]):
		tau_l = float(src["tau_s_l"])
	if src.get("tau_s_r", null) != null and _is_finite_num(src["tau_s_r"]):
		tau_r = float(src["tau_s_r"])
	if src.get("rms_residual_rpm_l", null) != null and _is_finite_num(src["rms_residual_rpm_l"]):
		rms_l = float(src["rms_residual_rpm_l"])
	if src.get("rms_residual_rpm_r", null) != null and _is_finite_num(src["rms_residual_rpm_r"]):
		rms_r = float(src["rms_residual_rpm_r"])

	return {
		"calibrated": has_cal,
		"k_rpm_per_duty_l": snappedf(k_l, 0.001),
		"k_rpm_per_duty_r": snappedf(k_r, 0.001),
		"deadband_duty_l": snappedf(db_l, 0.0001),
		"deadband_duty_r": snappedf(db_r, 0.0001),
		"tau_s_l": snappedf(float(tau_l), 0.0001) if tau_l != null else null,
		"tau_s_r": snappedf(float(tau_r), 0.0001) if tau_r != null else null,
		"rms_residual_rpm_l": snappedf(float(rms_l), 0.001) if rms_l != null else null,
		"rms_residual_rpm_r": snappedf(float(rms_r), 0.001) if rms_r != null else null,
	}


static func build_firmware_params_v1(
	cfg: RobotConfig,
	noise_profile_id: String = "nominal",
	catalog_sha256: String = "",
	motor_cal: Dictionary = {}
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
	var lr_cal := _resolve_lr_motor_cal(c, motor_cal)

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
		"LEFT_K_RPM_PER_DUTY": lr_cal["k_rpm_per_duty_l"],
		"RIGHT_K_RPM_PER_DUTY": lr_cal["k_rpm_per_duty_r"],
		"LEFT_DEADBAND_DUTY": lr_cal["deadband_duty_l"],
		"RIGHT_DEADBAND_DUTY": lr_cal["deadband_duty_r"],
		"LEFT_TAU_S": lr_cal["tau_s_l"],
		"RIGHT_TAU_S": lr_cal["tau_s_r"],
		"LEFT_RMS_RESIDUAL_RPM": lr_cal["rms_residual_rpm_l"],
		"RIGHT_RMS_RESIDUAL_RPM": lr_cal["rms_residual_rpm_r"],
	}

	return {
		"schema": FIRMWARE_PARAMS_SCHEMA,
		"status": FIRMWARE_DISCLAIMER,
		"reference_file": "firmware/pico2/config.py",
		"catalog_sha256": catalog_sha256,
		"noise_profile": HardwareNoiseProfile.normalize_profile_id(noise_profile_id),
		"motor_calibration": lr_cal,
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


static func _py_opt_float(val: Variant, decimals: int = 4) -> String:
	if val == null or not _is_finite_num(val):
		return "None"
	return ("%." + str(decimals) + "f") % float(val)


static func format_pico2_config_py(
	cfg: RobotConfig,
	noise_profile_id: String = "nominal",
	catalog_sha256: String = "",
	motor_cal: Dictionary = {}
) -> String:
	var p := build_firmware_params_v1(cfg, noise_profile_id, catalog_sha256, motor_cal)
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
		"# Per-side motor calibration (from tools/bench/fit_motor.py motor-calibration/v1 or nominal defaults).",
		"LEFT_K_RPM_PER_DUTY = %.3f" % float(k["LEFT_K_RPM_PER_DUTY"]),
		"RIGHT_K_RPM_PER_DUTY = %.3f" % float(k["RIGHT_K_RPM_PER_DUTY"]),
		"LEFT_DEADBAND_DUTY = %.4f" % float(k["LEFT_DEADBAND_DUTY"]),
		"RIGHT_DEADBAND_DUTY = %.4f" % float(k["RIGHT_DEADBAND_DUTY"]),
		"LEFT_TAU_S = %s" % _py_opt_float(k["LEFT_TAU_S"], 4),
		"RIGHT_TAU_S = %s" % _py_opt_float(k["RIGHT_TAU_S"], 4),
		"LEFT_RMS_RESIDUAL_RPM = %s" % _py_opt_float(k["LEFT_RMS_RESIDUAL_RPM"], 3),
		"RIGHT_RMS_RESIDUAL_RPM = %s" % _py_opt_float(k["RIGHT_RMS_RESIDUAL_RPM"], 3),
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
	var r01_start_cube_pass := bool(gates.get("r01_max_start_cube_12in_pass", true))
	var r01_cube_w := float(gates.get("r01_start_cube_width_in", overall_w_in))
	var r01_cube_l := float(gates.get("r01_start_cube_length_in", overall_l_in))
	var r01_cube_h := float(gates.get("r01_start_cube_height_in", overall_h_in))
	var r01_min_base_status := str(gates.get("r01_min_base_10x10x3_status", "QA01_COMPACT_STUDY"))
	var motor_hub_conflict := bool(gates.get("motor_hub_conflict", false))
	var d_shaft_note := str(gates.get("d_shaft_conflict_note", ""))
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
		{"id": "r01-max-start-cube-12in", "value_in": snappedf(maxf(maxf(r01_cube_w, r01_cube_l), r01_cube_h), 0.001), "limit": "<= 12.0 in", "pass": r01_start_cube_pass},
		{"id": "motor-body-gap", "value_mm": snappedf(motor_gap_mm, 0.01), "limit": ">= 8.0 mm", "pass": motor_gap_pass},
		{"id": "caster-riser-positive", "value_mm": snappedf(caster_riser_mm, 0.001), "limit": "> 0.0 mm", "pass": riser_pass},
		{"id": "hole-ligament-min", "value_mm": snappedf(min_lig, 0.01), "limit": ">= 4.0 mm", "pass": ligament_pass},
	]
	var all_pass := sizing_box_pass and r01_start_cube_pass and motor_gap_pass and riser_pass and ligament_pass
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
		"r01": {
			"max_start_cube_12in_pass": r01_start_cube_pass,
			"start_cube_width_in": snappedf(r01_cube_w, 0.001),
			"start_cube_length_in": snappedf(r01_cube_l, 0.001),
			"start_cube_height_in": snappedf(r01_cube_h, 0.001),
			"min_base_10x10x3_status": r01_min_base_status,
		},
		"d_shaft": {
			"motor_shaft_l_mm": snappedf(c.motor_shaft_l_mm, 0.01),
			"historical_step_shaft_l_mm": snappedf(RobotConfig.HISTORICAL_STEP_SHAFT_L_MM, 0.01),
			"hub_offset_mm": snappedf(c.hub_offset_mm, 0.01),
			"motor_hub_conflict": motor_hub_conflict,
			"d_shaft_conflict_note": d_shaft_note,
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
	var r01: Dictionary = rep.get("r01", {}) as Dictionary
	var dsh: Dictionary = rep.get("d_shaft", {}) as Dictionary
	var lines: PackedStringArray = PackedStringArray([
		"# Pico 2 (RP2350) & Compact Deck Bench Bring-Up Checklist",
		"",
		"> **UNMEASURED / AI-ASSISTED HOBBY & LEARNING TEMPLATE:** All dimensions, STLs, DXF, and firmware starting values in this bundle are generated from published Pololu specs and synthetic simulation parameters — not physically measured or competition-qualified hardware. Measure actual parts with calipers before cutting or energizing.",
		"",
		"## 1. Active Robot Geometry (`%s`)" % c.chassis_id,
		"- **Deck:** `%.1f x %.1f x 5.0 mm` (`%s`, mechanism `%s`)" % [float(rep["deck"]["width_mm"]), float(rep["deck"]["length_mm"]), c.chassis_shape, c.mechanism_id],
		"- **Track & Wheel:** `track = %.1f mm`, `wheel_d = %.1f mm`, `motor_gap = %.2f mm`" % [c.track_mm, c.wheel_diameter_mm, float(rep["lateral"]["motor_gap_mm"])],
		"- **Shaft-Down Stack-Up:** Deck top `%.2f mm`, bottom `%.2f mm`, rear ball-caster riser `%.3f mm` (`rear_caster_riser.stl`)" % [float(rep["deck"]["top_above_floor_mm"]), float(rep["deck"]["bottom_above_floor_mm"]), float(rep["stack"]["caster_riser_mm"])],
		"- **GM1 V3 R01 Start Cube (`<= 12.0 x 12.0 x 12.0 in`):** `%.3f x %.3f x %.3f in` (`pass=%s`), Minimum Base (`>= 10.0 x 10.0 x 3.0 in`): `%s`" % [float(r01.get("start_cube_width_in", 0.0)), float(r01.get("start_cube_length_in", 0.0)), float(r01.get("start_cube_height_in", 0.0)), "true" if bool(r01.get("max_start_cube_12in_pass", false)) else "false", str(r01.get("min_base_10x10x3_status", "QA01_COMPACT_STUDY"))],
		"- **Pololu #4754 D-Shaft Hub Check:** `%s`" % str(dsh.get("d_shaft_conflict_note", "")),
		"- **All Geometry Fit Checks Pass:** `%s`" % ("true" if bool(rep["all_checks_pass"]) else "false"),
		"",
		"## 2. Print & Caliper Verification (Before Drilling)",
		"- [ ] Print `deck_drill_template.svg` at **100% / Actual Size** and measure the **100.0 mm check bar** with calipers.",
		"- [ ] Dry-fit Pololu #1995 brackets, rear 3/4 in ball caster + `rear_caster_riser.stl`, and `scoop_mount_bracket.stl`.",
		"- [ ] Measure physical Pololu #4754 D-shaft length (`16.0 mm` published vs `22.0 mm` historical STEP) against wheel hub offset before finalizing `track_mm`.",
		"- [ ] Verify final assembled robot (with preloaded spare tire and stowed flag) fits inside the GM1 V3 `R01` **12.0 x 12.0 x 12.0 in** Start Cube and confirm `10.0 x 10.0 x 3.0 in` min-base status (`%s`) against organizer `QA01`." % str(r01.get("min_base_10x10x3_status", "QA01_COMPACT_STUDY")),
		"",
		"## 3. E02 Wheels-Elevated Bench Bring-Up (`pico2_wiring_pinout.svg`)",
		"- [ ] Confirm **5V -> 3.3V level shifting** on Pololu 37D quadrature encoder outputs (`GP6-GP9`) before connecting to Pico 2!",
		"- [ ] Confirm `12V` battery divider on `GP28` never exceeds `3.3V`.",
		"- [ ] Elevate drive wheels off the bench and test hardware E-Stop (`GP16`) cuts motor power immediately.",
		"- [ ] Compare `config_sim_export.py` side-by-side with `firmware/pico2/config.py` (never blindly overwrite).",
		"",
		"## 4. E03 Motor Identification & Floor Calibration",
		"- [ ] Run `tools/bench/fit_motor.py` on wheel-elevated step response logs to produce `motor-calibration/v1` JSON (or `arena_sim/tools/compare_bench_telemetry.py` for sim-vs-bench residuals + `caliper-bench/1` export).",
		"- [ ] Measure physical `wheel_diameter_mm`, `track_mm`, `surface_mu`, and battery sag under load, then import back into Arena Sim (`Swap Parts` -> `Workbench Calibration Overrides` or `Save & RL` -> `Import Bench JSON`).",
		"",
		"## 5. Additive MicroPython Parity Modules (Optional Bench Testing — Not Flashed)",
		"- [ ] Run `firmware/pico2/preflight_v2.py` (`run_bench_preflight`) before floor trials to verify bus voltage, E-stop/driver-fault latch, forward encoder polarity under a brief low-duty nudge, ToF channels, `routes/*.rt`, and optional `rl_policy_sim_export.py`.",
		"- [ ] Load exported `config_sim_export.py` with `firmware/pico2/runner_cal.py` (`CalibratedRunner`) for asymmetric L/R feed-forward compensation without overwriting sealed `firmware/pico2/config.py`.",
		"- [ ] Load exported `field_tables_sim_export.py` with `firmware/pico2/estimator_v2.py` (`EstimatorBoardV2`) for analytic Joseph-form ToF/line EKF updates, and `firmware/pico2/mission_v2.py` (`MissionSessionV2` / `eval_rl_policy_v2`) with the exported `routes/*.rt` bundle (and optional `rl_policy_sim_export.py`) to run closed-loop bench trials & record `mission-log-v1` JSONL.",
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


static func _dedup_route_pts(route_pts: PackedVector2Array, eps: float = 1e-5) -> Array[Vector2]:
	var out: Array[Vector2] = []
	for p in route_pts:
		if not is_finite(p.x) or not is_finite(p.y):
			continue
		if out.is_empty() or out[out.size() - 1].distance_to(p) > eps:
			out.append(p)
	return out


static func _resample_route_pts(points: Array[Vector2], req_step: float) -> Dictionary:
	var n_in := points.size()
	if n_in == 0:
		return {"pts": [] as Array[Vector2], "step_in": req_step}
	if n_in == 1:
		return {"pts": [points[0]] as Array[Vector2], "step_in": req_step}
	var lengths: Array[float] = []
	var total := 0.0
	for i in range(n_in - 1):
		var seg_len := points[i].distance_to(points[i + 1])
		lengths.append(seg_len)
		total += seg_len
	if total <= 1e-6:
		return {"pts": [points[0]] as Array[Vector2], "step_in": req_step}
	var n := maxi(1, int(roundf(total / maxf(0.05, req_step))))
	var actual_step := total / float(n)
	var out: Array[Vector2] = []
	var seg := 0
	var start_s := 0.0
	for k in range(n + 1):
		var s := total * float(k) / float(n)
		while seg < lengths.size() - 1 and start_s + lengths[seg] < s:
			start_s += lengths[seg]
			seg += 1
		var sl := lengths[seg]
		var t := clampf((s - start_s) / sl, 0.0, 1.0) if sl > 1e-9 else 0.0
		out.append(points[seg].lerp(points[seg + 1], t))
	return {"pts": out, "step_in": actual_step}


static func _smooth_route_pts(route_pts: PackedVector2Array, span_in: float = 4.0, passes: int = 2, step_in: float = 0.5) -> PackedVector2Array:
	var dedup := _dedup_route_pts(route_pts)
	if dedup.size() < 3:
		return route_pts
	var res := _resample_route_pts(dedup, step_in)
	var pts: Array[Vector2] = res["pts"]
	var actual_step := float(res["step_in"])
	if pts.size() < 3:
		return route_pts
	var reach := maxi(1, int(roundf(span_in / maxf(0.05, actual_step))))
	for _p in range(passes):
		var nxt: Array[Vector2] = []
		nxt.resize(pts.size())
		for i in range(pts.size()):
			var w := mini(reach, mini(i, pts.size() - 1 - i))
			var acc := Vector2.ZERO
			var cnt := 0
			for j in range(i - w, i + w + 1):
				acc += pts[j]
				cnt += 1
			nxt[i] = acc / float(maxi(1, cnt))
		pts = nxt
	var out := PackedVector2Array()
	for p in pts:
		out.append(p)
	return out


static func build_rt10_route_bytes(
	route_pts: PackedVector2Array,
	step_in: float = 0.5,
	cruise_speed_in_s: float = 12.0,
	cfg: RobotConfig = null
) -> PackedByteArray:
	var req_step := clampf(step_in, 0.05, 10.0) if is_finite(step_in) else 0.5
	var v_top := clampf(cruise_speed_in_s, 1.5, 60.0) if is_finite(cruise_speed_in_s) else 12.0
	var dedup := _dedup_route_pts(route_pts)
	var res := _resample_route_pts(dedup, req_step)
	var pts: Array[Vector2] = res["pts"]
	var actual_step := float(res["step_in"])
	var count := pts.size()

	var buf := StreamPeerBuffer.new()
	buf.big_endian = false
	buf.resize(12 + 20 * count)
	buf.put_data("RT10".to_ascii_buffer())
	buf.put_u32(count)
	buf.put_float(actual_step)

	if count == 0:
		return buf.data_array
	if count == 1:
		buf.put_float(pts[0].x)
		buf.put_float(pts[0].y)
		buf.put_float(0.0)
		buf.put_float(0.0)
		buf.put_float(0.0)
		return buf.data_array

	var heads: Array[float] = []
	heads.resize(count)
	for i in range(count - 1):
		var h := atan2(pts[i + 1].y - pts[i].y, pts[i + 1].x - pts[i].x)
		if i > 0:
			h = heads[i - 1] + SensorSuite.wrap_angle(h - heads[i - 1])
		heads[i] = h
	heads[count - 1] = heads[count - 2]

	var span := maxi(1, int(roundf(2.0 / maxf(0.05, actual_step))))
	var kappa: Array[float] = []
	kappa.resize(count)
	for i in range(count):
		var a := maxi(0, i - span)
		var b := mini(count - 1, i + span)
		kappa[i] = (heads[b] - heads[a]) / (float(b - a) * actual_step) if b > a else 0.0

	var half_track_in := 3.976
	var lateral_in_s2 := 38.6
	var yaw_rate_rad_s := 2.5
	var yaw_accel_rad_s2 := 4.5
	var accel_in_s2 := 23.6
	var brake_in_s2 := 39.4
	var least_grip := 0.2
	if cfg != null:
		var fw_p := build_firmware_params_v1(cfg)
		var fw_k: Dictionary = fw_p.get("constants", {}) as Dictionary
		var gates := cfg.evaluate_gates()
		half_track_in = maxf(1.0, (cfg.track_mm * 0.5) * 0.001 * RobotConfig.M_TO_IN)
		var cfg_v_max_in_s := float(gates.get("max_wheel_speed_m_s", 0.0)) * RobotConfig.USABLE_SPEED_FRACTION * RobotConfig.M_TO_IN
		if is_finite(cfg_v_max_in_s) and cfg_v_max_in_s > 1.5:
			v_top = minf(v_top, cfg_v_max_in_s)
		var cfg_w_max := (float(gates.get("max_wheel_speed_m_s", 0.0)) * RobotConfig.USABLE_SPEED_FRACTION) / maxf(0.03, cfg.track_mm * 0.5 * 0.001)
		if is_finite(cfg_w_max) and cfg_w_max > 0.5:
			yaw_rate_rad_s = clampf(cfg_w_max, 1.0, 6.0)
		var lat_g_in_s2 := cfg.surface_mu * cfg.driven_weight_fraction * RobotConfig.USABLE_LATERAL_FRACTION * RobotConfig.G_MPS2 * RobotConfig.M_TO_IN
		lateral_in_s2 = clampf(lat_g_in_s2, 12.0, 120.0)
		accel_in_s2 = maxf(6.0, float(fw_k.get("MAX_ACCEL_M_S2", 0.6)) * RobotConfig.M_TO_IN)
		brake_in_s2 = maxf(10.0, float(fw_k.get("MAX_BRAKE_M_S2", 1.0)) * RobotConfig.M_TO_IN)
		yaw_accel_rad_s2 = clampf(float(fw_k.get("MAX_YAW_ACCEL_RAD_S2", 4.5)), 1.5, 8.0)

	var spd: Array[float] = []
	spd.resize(count)
	for i in range(count):
		var bend := absf(kappa[i])
		var cap := minf(v_top, v_top / (1.0 + bend * half_track_in))
		if bend > 1e-6:
			cap = minf(cap, minf(sqrt(lateral_in_s2 / bend), yaw_rate_rad_s / bend))
		var i_prev := maxi(0, i - 1)
		var i_next := mini(count - 1, i + 1)
		var dkappa := absf(kappa[i_next] - kappa[i_prev]) / (2.0 * actual_step)
		if dkappa > 1e-6:
			cap = minf(cap, sqrt(yaw_accel_rad_s2 / dkappa))
		spd[i] = maxf(0.0, cap)

	spd[0] = minf(spd[0], 0.0)
	spd[count - 1] = minf(spd[count - 1], 0.0)
	for i in range(count - 2, -1, -1):
		var used_b := spd[i + 1] * spd[i + 1] * absf(kappa[i + 1]) / lateral_in_s2
		var share_b := maxf(least_grip, sqrt(maxf(0.0, 1.0 - used_b * used_b)))
		spd[i] = minf(spd[i], sqrt(spd[i + 1] * spd[i + 1] + 2.0 * brake_in_s2 * share_b * actual_step))
	for i in range(1, count):
		var used_a := spd[i - 1] * spd[i - 1] * absf(kappa[i - 1]) / lateral_in_s2
		var share_a := maxf(least_grip, sqrt(maxf(0.0, 1.0 - used_a * used_a)))
		spd[i] = minf(spd[i], sqrt(spd[i - 1] * spd[i - 1] + 2.0 * accel_in_s2 * share_a * actual_step))

	for i in range(count):
		buf.put_float(pts[i].x)
	for i in range(count):
		buf.put_float(pts[i].y)
	for i in range(count):
		buf.put_float(heads[i])
	for i in range(count):
		buf.put_float(kappa[i])
	for i in range(count):
		buf.put_float(spd[i])

	return buf.data_array


static func _py_point_list(pts: Array) -> String:
	var parts: PackedStringArray = PackedStringArray()
	for p in pts:
		if p is Vector2:
			var v := p as Vector2
			parts.append("[%.4f, %.4f]" % [v.x, v.y])
		elif p is Array and (p as Array).size() >= 2:
			var arr := p as Array
			parts.append("[%.4f, %.4f]" % [float(arr[0]), float(arr[1])])
	return "[" + ", ".join(parts) + "]"


static func format_pico2_field_tables_py(world: RulesetWorld, cfg: RobotConfig) -> String:
	var c := cfg if cfg != null else RobotConfig.default_config(null)
	var w := world
	if w == null:
		var cat := ArenaCatalog.load_default()
		if cat != null:
			w = RulesetWorld.build(cat, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")

	var counts_per_rev := maxi(1, int(roundf(float(c.motor_output_cpr) * 0.25)))
	var wheel_radius_in := (c.wheel_diameter_mm * 0.5) * 0.001 * RobotConfig.M_TO_IN
	var tof_max_in := SensorSuite.MAX_RANGE_IN
	var gyro_noise := EkfEstimator.GYRO_NOISE_RAD_S
	var line_noise := EkfEstimator.LINE_NOISE_IN
	var shallowest := EkfEstimator.SHALLOWEST_CROSSING

	var refl_strs: PackedStringArray = PackedStringArray()
	for off in SensorSuite.get_reflectance_offsets(c.chassis_length_in, c.chassis_width_in, c.chassis_shape):
		refl_strs.append("[%.15f, %.15f]" % [off.x, off.y])

	var tof_strs: PackedStringArray = PackedStringArray()
	for wr in SensorSuite.get_ekf_wall_rays(c.chassis_length_in, c.chassis_width_in, c.chassis_shape):
		tof_strs.append("[%.15f, %.15f, %.16f]" % [
			float(wr["forward_in"]), float(wr["lateral_in"]), float(wr["angle_rad"])
		])

	var barrier_strs: PackedStringArray = PackedStringArray()
	var barriers_src: Array = w.barriers_in if w != null else [
		{"x0": 0.0, "y0": 0.0, "x1": 96.0, "y1": 1.0},
		{"x0": 0.0, "y0": 47.0, "x1": 96.0, "y1": 48.0},
		{"x0": 0.0, "y0": 1.0, "x1": 1.0, "y1": 47.0},
		{"x0": 95.0, "y0": 1.0, "x1": 96.0, "y1": 47.0},
		{"x0": 44.0, "y0": 23.5, "x1": 80.0, "y1": 24.5},
		{"x0": 26.479, "y0": 16.026, "x1": 27.999, "y1": 31.979},
	]
	for b in barriers_src:
		if b is Dictionary:
			var bd := b as Dictionary
			var x0 := float(bd.get("x0", 0.0))
			var y0 := float(bd.get("y0", 0.0))
			var x1 := float(bd.get("x1", 0.0))
			var y1 := float(bd.get("y1", 0.0))
			barrier_strs.append("[[%.4f, %.4f], [%.4f, %.4f], [%.4f, %.4f], [%.4f, %.4f]]" % [
				x0, y0, x1, y0, x1, y1, x0, y1
			])

	var box_goal_strs: PackedStringArray = PackedStringArray()
	if w != null and not w.pit_boxes_in.is_empty():
		for pb in w.pit_boxes_in:
			var bid := int(pb.get("box", 0))
			if bid >= 1 and bid <= 3:
				var gx := float(pb.get("x0", 1.0)) + 7.6
				var gy := 0.5 * (float(pb.get("y0", 3.0)) + float(pb.get("y1", 15.0)))
				box_goal_strs.append("%d: [%.4f, %.4f]" % [bid, gx, gy])
	if box_goal_strs.is_empty():
		box_goal_strs = PackedStringArray(["1: [8.6000, 9.0000]", "2: [8.6000, 24.0000]", "3: [8.6000, 39.0000]"])

	var tag_p := w.tag_pose_in if w != null else Vector2(28.0, 39.0)
	var cd := w.center_divider_in if (w != null and not w.center_divider_in.is_empty()) else {"x0": 44.0, "y0": 23.5, "x1": 80.0, "y1": 24.5}

	var lines: PackedStringArray = PackedStringArray([
		"# Pico 2 simulation-derived field tables export (field_tables_sim_export.py).",
		"# WARNING: " + FIRMWARE_DISCLAIMER,
		"# Does not overwrite firmware/pico2/field_tables.py.",
		"",
		"COUNTS_PER_REV = %d" % counts_per_rev,
		"WHEEL_RADIUS_IN = %.16f" % wheel_radius_in,
		"TOF_MAX_IN = %.1f" % tof_max_in,
		"GYRO_NOISE_RAD_S = %.4f" % gyro_noise,
		"LINE_NOISE_IN = %.4f" % line_noise,
		"SHALLOWEST_CROSSING = %.4f" % shallowest,
		"REFLECTANCE_OFFSETS = [" + ", ".join(refl_strs) + "]",
		"TOF_SENSORS = [" + ", ".join(tof_strs) + "]",
		"",
		"BARRIERS = [" + ", ".join(barrier_strs) + "]",
		"BAND_OUTER = " + _py_point_list(SensorSuite.DEFAULT_OUTER_RING),
		"BAND_INNER = " + _py_point_list(SensorSuite.DEFAULT_INNER_RING),
		"",
		"BOX_GOALS = {" + ", ".join(box_goal_strs) + "}",
		"TAG_POSE_IN = [%.4f, %.4f]" % [tag_p.x, tag_p.y],
		"DIVIDER_RECT = [%.4f, %.4f, %.4f, %.4f]" % [
			float(cd.get("x0", 44.0)), float(cd.get("y0", 23.5)),
			float(cd.get("x1", 80.0)), float(cd.get("y1", 24.5))
		],
	])
	return "\n".join(lines) + "\n"


static func format_pico2_rl_policy_py(policy_spec: Dictionary) -> String:
	var schema_s := str(policy_spec.get("schema", "rl-policy/1"))
	var pid_s := str(policy_spec.get("policy_id", "exported_rl_policy"))
	var arch_s := str(policy_spec.get("arch", "linear"))
	var hdim := int(policy_spec.get("hidden_dim", 0))
	var raw_w: Variant = policy_spec.get("weights", [])
	var w_parts: PackedStringArray = PackedStringArray()
	if raw_w is Array:
		for wv in (raw_w as Array):
			w_parts.append("%.8f" % float(wv))
	var rows: PackedStringArray = PackedStringArray()
	var per_row := 6
	var i := 0
	while i < w_parts.size():
		var chunk: PackedStringArray = PackedStringArray()
		var j := 0
		while j < per_row and (i + j) < w_parts.size():
			chunk.append(w_parts[i + j])
			j += 1
		rows.append("    " + ", ".join(chunk) + ",")
		i += per_row
	var lines := PackedStringArray([
		"# Generated by Arena Sim (SYNTHETIC / NOT VALIDATED ON PHYSICAL HARDWARE)",
		"# MicroPython RP2350-compatible RL policy export for firmware/pico2/mission_v2.py",
		"# Usage: from rl_policy_sim_export import POLICY; v, w = eval_rl_policy_v2(POLICY['weights'], obs, arch=POLICY['arch'], hidden_dim=POLICY['hidden_dim'])",
		"",
		"SCHEMA = \"%s\"" % schema_s.replace("\"", "'"),
		"POLICY_ID = \"%s\"" % pid_s.replace("\"", "'"),
		"ARCH = \"%s\"" % arch_s.replace("\"", "'"),
		"HIDDEN_DIM = %d" % hdim,
		"OBS_LEN = %d" % MissionController.OBS_LEN,
		"WEIGHTS = (",
	])
	for r in rows:
		lines.append(r)
	lines.append_array([
		")",
		"POLICY = {",
		"    \"schema\": SCHEMA,",
		"    \"policy_id\": POLICY_ID,",
		"    \"arch\": ARCH,",
		"    \"hidden_dim\": HIDDEN_DIM,",
		"    \"obs_len\": OBS_LEN,",
		"    \"weights\": WEIGHTS,",
		"}",
	])
	return "\n".join(lines) + "\n"


static func build_pico2_flash_bundle_zip_bytes(
	world: RulesetWorld,
	cfg: RobotConfig,
	mc: Variant = null,
	noise_profile_id: String = "nominal",
	catalog_sha256: String = "",
	include_rl_policy: bool = false
) -> PackedByteArray:
	var c := cfg if cfg != null else RobotConfig.default_config(null)
	var w := world
	var cat: ArenaCatalog = null
	if w == null:
		cat = ArenaCatalog.load_default()
		if cat != null:
			w = RulesetWorld.build(cat, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100, "single_plush")
	var cat_sha := catalog_sha256
	if cat_sha.is_empty() and w != null:
		cat_sha = w.catalog_sha256
	var layout := ArenaLayoutModel.from_world(w) if w != null else null

	var ctrl_mode := "classical"
	var contact_aware := false
	var pit_align := false
	var cruise_in_s := 12.0
	var mc_routes: Dictionary = {}
	if mc != null and mc is Object:
		var mco := mc as Object
		var cm_v: Variant = mco.get("controller_mode")
		if cm_v is String and not str(cm_v).is_empty():
			ctrl_mode = str(cm_v)
		var ca_v: Variant = mco.get("contact_aware_lanes")
		if ca_v != null:
			contact_aware = bool(ca_v)
		var pa_v: Variant = mco.get("pit_align_entry")
		if pa_v != null:
			pit_align = bool(pa_v)
		var cr_v: Variant = mco.get("_cruise_in_s")
		if _is_finite_num(cr_v):
			cruise_in_s = float(cr_v)
		var r_v: Variant = mco.get("_routes")
		if r_v is Dictionary:
			mc_routes = r_v as Dictionary

	var build_for_box := func(box_id: int) -> Dictionary:
		var sm := MissionExchangeSm.new()
		sm.configure(w, c, {
			"physical_exchange": true,
			"pit_align_entry": pit_align,
			"attempt_exchange": c.has_pickup,
			"resolved_box": box_id,
		})
		var rp := MissionRoutePlanner.new()
		rp.set_callbacks(
			func(pts: PackedVector2Array) -> MissionController.RoutePath:
				return MissionController.RoutePath.new(pts),
			Callable(sm, "pit_corner_and_goal")
		)
		rp.configure(w, c, layout, {
			"controller_mode": ctrl_mode,
			"contact_aware_lanes": contact_aware,
			"pit_align_entry": pit_align,
			"resolved_box": box_id,
		})
		rp.reset_state()
		rp.build_routes()
		return rp.routes

	var box1_routes: Dictionary = build_for_box.call(1)
	var enter_pts := PackedVector2Array()
	var lap_pts := PackedVector2Array()
	if mc_routes.has("ENTER") and mc_routes["ENTER"] != null and not (mc_routes["ENTER"].pts as PackedVector2Array).is_empty():
		enter_pts = mc_routes["ENTER"].pts
	elif box1_routes.has("ENTER") and box1_routes["ENTER"] != null:
		enter_pts = box1_routes["ENTER"].pts
	if mc_routes.has("LAP") and mc_routes["LAP"] != null and not (mc_routes["LAP"].pts as PackedVector2Array).is_empty():
		lap_pts = mc_routes["LAP"].pts
	elif box1_routes.has("LAP") and box1_routes["LAP"] != null:
		lap_pts = box1_routes["LAP"].pts

	var entries: Array[Dictionary] = [
		{"name": "routes/enter.rt", "bytes": build_rt10_route_bytes(enter_pts, 0.5, cruise_in_s, c)},
		{"name": "routes/lap.rt", "bytes": build_rt10_route_bytes(lap_pts, 0.5, cruise_in_s, c)},
	]

	for box_id in [1, 2, 3]:
		var broutes: Dictionary = box1_routes if box_id == 1 else build_for_box.call(box_id)
		var to_pts := PackedVector2Array()
		var exit_pts := PackedVector2Array()
		if broutes.has("TO_PIT") and broutes["TO_PIT"] != null:
			to_pts = _smooth_route_pts(broutes["TO_PIT"].pts, 4.0, 2, 0.5)
		if broutes.has("EXIT_PIT") and broutes["EXIT_PIT"] != null:
			exit_pts = _smooth_route_pts(broutes["EXIT_PIT"].pts, 4.0, 2, 0.5)
		entries.append({"name": "routes/to_pit_%d.rt" % box_id, "bytes": build_rt10_route_bytes(to_pts, 0.5, minf(8.0, cruise_in_s), c)})
		entries.append({"name": "routes/exit_pit_%d.rt" % box_id, "bytes": build_rt10_route_bytes(exit_pts, 0.5, minf(8.0, cruise_in_s), c)})

	entries.append({"name": "field_tables_sim_export.py", "bytes": format_pico2_field_tables_py(w, c).to_utf8_buffer()})
	entries.append({"name": "config_sim_export.py", "bytes": format_pico2_config_py(c, noise_profile_id, cat_sha).to_utf8_buffer()})
	if include_rl_policy and mc != null and mc is Object and (mc as Object).has_method("get_active_rl_policy_spec"):
		var spec_v: Variant = (mc as Object).call("get_active_rl_policy_spec")
		if spec_v is Dictionary and bool((spec_v as Dictionary).get("is_rl", false)) and not ((spec_v as Dictionary).get("weights", []) as Array).is_empty():
			entries.append({"name": "rl_policy_sim_export.py", "bytes": format_pico2_rl_policy_py(spec_v as Dictionary).to_utf8_buffer()})
	return build_zip_bytes(entries)


static func build_pico2_flash_bundle_zip_base64(
	world: RulesetWorld,
	cfg: RobotConfig,
	mc: Variant = null,
	noise_profile_id: String = "nominal",
	catalog_sha256: String = "",
	include_rl_policy: bool = false
) -> String:
	return Marshalls.raw_to_base64(build_pico2_flash_bundle_zip_bytes(world, cfg, mc, noise_profile_id, catalog_sha256, include_rl_policy))


static func _make_telemetry_v1_line(
	seq: int,
	t_ms: int,
	mode: String,
	enc_l: int,
	enc_r: int,
	cmd_l: float,
	cmd_r: float,
	pwm_l: float,
	pwm_r: float,
	rpm_l: float,
	rpm_r: float,
	i_l: float,
	i_r: float,
	vbat: float,
	loop_us: int
) -> String:
	var rec := {
		"v": 1,
		"seq": seq,
		"t_ms": t_ms,
		"mode": mode,
		"enc": [enc_l, enc_r],
		"cmd": [snappedf(cmd_l, 0.0001), snappedf(cmd_r, 0.0001)],
		"pwm": [snappedf(pwm_l, 0.0001), snappedf(pwm_r, 0.0001)],
		"rpm": [snappedf(rpm_l, 0.0001), snappedf(rpm_r, 0.0001)],
		"i_a": [snappedf(i_l, 0.0001), snappedf(i_r, 0.0001)],
		"vbat": snappedf(vbat, 0.001),
		"estop": false,
		"stop_reason": null,
		"loop_us": maxi(0, loop_us),
	}
	return JSON.stringify(rec)


static func run_virtual_e02_e03_bench(cfg: RobotConfig, opts: Dictionary = {}) -> Dictionary:
	var c := cfg if cfg != null else RobotConfig.default_config(null)
	var control_hz := 200
	var dt := 1.0 / float(control_hz)
	var log_every := 4
	var cpr_x1 := maxi(1, int(roundf(float(c.motor_output_cpr) * 0.25)))
	var wheel_r_m := maxf(0.005, (c.wheel_diameter_mm * 0.5) * 0.001)
	var half_track_m := maxf(0.02, (c.track_mm * 0.5) * 0.001)
	var rad_s_to_rpm := 60.0 / TAU
	var gates := c.evaluate_gates()
	var total_mass := maxf(0.2, float(gates.get("total_mass_kg", c.get_total_mass_kg())))
	var mj := c.to_mujoco_params()
	var yaw_inertia := maxf(1e-4, float(mj.get("yaw_inertia_kg_m2", 0.015)))

	# Merge hardware_noise / motor_calibration overrides
	var hw_noise: Dictionary = {}
	if opts.has("hardware_noise") and (opts["hardware_noise"] is Dictionary):
		hw_noise = (opts["hardware_noise"] as Dictionary).duplicate(true)
	if opts.has("motor_calibration") and (opts["motor_calibration"] is Dictionary):
		var mc_d := opts["motor_calibration"] as Dictionary
		if mc_d.has("hardware_noise_patch") and (mc_d["hardware_noise_patch"] is Dictionary):
			var hp := mc_d["hardware_noise_patch"] as Dictionary
			for hk in hp.keys():
				hw_noise[hk] = hp[hk]
		else:
			var lr_c := _resolve_lr_motor_cal(c, mc_d)
			if bool(lr_c.get("calibrated", false)):
				hw_noise["is_nominal"] = false
				hw_noise["k_rpm_per_duty_l"] = float(lr_c["k_rpm_per_duty_l"])
				hw_noise["k_rpm_per_duty_r"] = float(lr_c["k_rpm_per_duty_r"])
				hw_noise["deadband_duty_l"] = maxf(0.0, float(lr_c["deadband_duty_l"]))
				hw_noise["deadband_duty_r"] = maxf(0.0, float(lr_c["deadband_duty_r"]))
				if lr_c["tau_s_l"] != null:
					hw_noise["tau_s_l"] = float(lr_c["tau_s_l"])
				if lr_c["tau_s_r"] != null:
					hw_noise["tau_s_r"] = float(lr_c["tau_s_r"])

	var use_noise := (not hw_noise.is_empty()) and (not bool(hw_noise.get("is_nominal", true)))
	var v_drop := float(hw_noise.get("voltage_drop_v", 0.0)) if use_noise else 0.0
	var extra_r := float(hw_noise.get("extra_r_ohm", 0.0)) if use_noise else 0.0
	var source_v := maxf(1.0, c.source_voltage_v - maxf(0.0, v_drop))
	var rated_v := maxf(1.0, c.motor_voltage_v)
	var r_source := maxf(0.0, c.source_resistance_ohm + maxf(0.0, extra_r))
	var stall_a := maxf(0.1, c.motor_stall_a)
	var limit_a := maxf(0.1, c.driver_current_limit_a)
	var no_load_a := clampf(c.motor_no_load_a, 0.0, stall_a - 1e-4)

	var scale_l := float(hw_noise.get("motor_scale_l", 1.0)) if use_noise else 1.0
	var scale_r := float(hw_noise.get("motor_scale_r", 1.0)) if use_noise else 1.0
	var k_rpm_l := float(hw_noise.get("k_rpm_per_duty_l", 0.0))
	var k_rpm_r := float(hw_noise.get("k_rpm_per_duty_r", 0.0))
	if k_rpm_l <= 0.0 and c.k_rpm_per_duty_l > 0.0:
		k_rpm_l = c.k_rpm_per_duty_l
	if k_rpm_r <= 0.0 and c.k_rpm_per_duty_r > 0.0:
		k_rpm_r = c.k_rpm_per_duty_r
	var eff_k_l := k_rpm_l if k_rpm_l > 0.0 else (c.motor_no_load_rpm * maxf(0.1, scale_l))
	var eff_k_r := k_rpm_r if k_rpm_r > 0.0 else (c.motor_no_load_rpm * maxf(0.1, scale_r))
	var raw_db_l := float(hw_noise.get("deadband_duty_l", 0.0))
	var raw_db_r := float(hw_noise.get("deadband_duty_r", 0.0))
	if absf(raw_db_l) <= 1e-9 and absf(c.deadband_duty_l) > 1e-9:
		raw_db_l = c.deadband_duty_l
	if absf(raw_db_r) <= 1e-9 and absf(c.deadband_duty_r) > 1e-9:
		raw_db_r = c.deadband_duty_r
	var db_l := clampf(raw_db_l, 0.0, 0.90)
	var db_r := clampf(raw_db_r, 0.0, 0.90)
	var raw_tau_l := float(hw_noise.get("tau_s_l", 0.0))
	var raw_tau_r := float(hw_noise.get("tau_s_r", 0.0))
	if raw_tau_l <= 0.0 and c.tau_s_l > 0.0:
		raw_tau_l = c.tau_s_l
	if raw_tau_r <= 0.0 and c.tau_s_r > 0.0:
		raw_tau_r = c.tau_s_r
	var tau_l := maxf(0.025, raw_tau_l if raw_tau_l > 0.0 else 0.045)
	var tau_r := maxf(0.025, raw_tau_r if raw_tau_r > 0.0 else 0.045)
	var mu_eff := c.surface_mu * (float(hw_noise.get("surface_mu_scale", 1.0)) if use_noise else 1.0)
	var r_arm := RobotDynamics.compute_winding_armature_ohm(c)

	# --- Part 1: Virtual E02 (Elevated-Wheel BENCH Open-Loop Duty Steps) ---
	var steps: Array[float] = [0.25, 0.45, 0.65, 0.85]
	if opts.has("duty_steps") and (opts["duty_steps"] is Array):
		var parsed_steps: Array[float] = []
		for sv in (opts["duty_steps"] as Array):
			if _is_finite_num(sv) and absf(float(sv)) > 0.02:
				parsed_steps.append(clampf(float(sv), -1.0, 1.0))
		if parsed_steps.size() >= 2:
			steps = parsed_steps
	var hold_ms := clampi(int(opts.get("hold_ms", 600)), 200, 4000)
	var settle_ms := clampi(int(opts.get("settle_ms", 200)), 60, 2000)
	var hold_ticks := maxi(16, int(roundf(float(hold_ms) * 0.001 * float(control_hz))))
	var settle_ticks := maxi(4, int(roundf(float(settle_ms) * 0.001 * float(control_hz))))

	var e02_lines: PackedStringArray = PackedStringArray()
	var enc_accum := Vector2.ZERO
	var enc_counts := Vector2i.ZERO
	var prev_enc_counts := Vector2i.ZERO
	var omega_l := 0.0
	var omega_r := 0.0
	var seq_e02 := 0
	var tick_e02 := 0
	var energy_mwh := 0.0
	var thermal_dt_c := 0.0

	for step_i in range(steps.size()):
		var step_duty := steps[step_i]
		for phase_k in range(2):
			var n_ticks := hold_ticks if phase_k == 0 else settle_ticks
			var cmd_duty := step_duty if phase_k == 0 else 0.0
			for _ti in range(n_ticks):
				var t_ms := tick_e02 * 5
				var eff_l := 0.0 if absf(cmd_duty) <= db_l else signf(cmd_duty) * (absf(cmd_duty) - db_l)
				var eff_r := 0.0 if absf(cmd_duty) <= db_r else signf(cmd_duty) * (absf(cmd_duty) - db_r)

				var bus_v := source_v
				var i_l := 0.0
				var i_r := 0.0
				var ideal_omega_l := maxf(1e-3, (eff_k_l / rad_s_to_rpm) / maxf(0.1, 1.0 - no_load_a / stall_a))
				var ideal_omega_r := maxf(1e-3, (eff_k_r / rad_s_to_rpm) / maxf(0.1, 1.0 - no_load_a / stall_a))
				for _bi in range(4):
					i_l = clampf(stall_a * (eff_l * bus_v / rated_v - omega_l / ideal_omega_l), -limit_a, limit_a)
					i_r = clampf(stall_a * (eff_r * bus_v / rated_v - omega_r / ideal_omega_r), -limit_a, limit_a)
					var sup_a := maxf(0.0, eff_l * i_l) + maxf(0.0, eff_r * i_r)
					bus_v = maxf(1.0, source_v - r_source * sup_a)

				var tgt_omega_l := (eff_k_l * eff_l * (bus_v / rated_v)) / rad_s_to_rpm
				var tgt_omega_r := (eff_k_r * eff_r * (bus_v / rated_v)) / rad_s_to_rpm
				var a_l := dt / (tau_l + dt)
				var a_r := dt / (tau_r + dt)
				omega_l = lerpf(omega_l, tgt_omega_l, a_l)
				omega_r = lerpf(omega_r, tgt_omega_r, a_r)

				enc_accum.x += (omega_l * dt / TAU) * float(cpr_x1)
				enc_accum.y += (omega_r * dt / TAU) * float(cpr_x1)
				enc_counts = Vector2i(int(floor(enc_accum.x)), int(floor(enc_accum.y)))

				var sup_tot := maxf(0.0, eff_l * i_l) + maxf(0.0, eff_r * i_r)
				energy_mwh = RobotDynamics.step_energy_mwh(energy_mwh, RobotDynamics.compute_electrical_power_w(bus_v, sup_tot), dt)
				thermal_dt_c = RobotDynamics.step_thermal_delta_c(thermal_dt_c, i_l, i_r, r_arm, dt)

				if tick_e02 % log_every == 0:
					var log_dt := dt * float(log_every)
					var dc := enc_counts - prev_enc_counts
					var rpm_meas_l := (float(dc.x) / float(cpr_x1) / log_dt) * 60.0 if tick_e02 > 0 else (omega_l * rad_s_to_rpm)
					var rpm_meas_r := (float(dc.y) / float(cpr_x1) / log_dt) * 60.0 if tick_e02 > 0 else (omega_r * rad_s_to_rpm)
					prev_enc_counts = enc_counts
					e02_lines.append(_make_telemetry_v1_line(
						seq_e02, t_ms, "BENCH",
						enc_counts.x, enc_counts.y,
						cmd_duty, cmd_duty,
						cmd_duty, cmd_duty,
						rpm_meas_l, rpm_meas_r,
						i_l, i_r, bus_v, 220
					))
					seq_e02 += 1
				tick_e02 += 1

	# --- Part 2: Virtual E03 (1 m Straight + 360 deg Spin Floor Trials in DRIVE Mode) ---
	var max_wheel_rpm_lim := clampf(floorf(c.motor_no_load_rpm * (10.5 / rated_v) * 0.80 / 5.0) * 5.0, 15.0, c.motor_no_load_rpm * 0.80)
	var max_wheel_speed_m_s := max_wheel_rpm_lim / rad_s_to_rpm * wheel_r_m
	var max_accel_m_s2 := 0.6
	var max_brake_m_s2 := 1.0
	var max_yaw_accel := 4.5
	var kp := 0.004
	var ki := 0.03
	var kff_l := 1.0 / maxf(1.0, eff_k_l)
	var kff_r := 1.0 / maxf(1.0, eff_k_r)
	var max_slew := 4.0

	var straight_len_m := clampf(float(opts.get("straight_length_m", 1.0)), 0.25, 3.0)
	var req_speed_in_s := clampf(float(opts.get("straight_speed_in_s", 8.0)), 2.0, 20.0)
	var straight_speed_m_s := minf(req_speed_in_s * RobotConfig.IN_TO_M, 0.85 * max_wheel_speed_m_s)
	var req_spin_revs := clampf(float(opts.get("spin_revolutions", 1.0)), 0.25, 3.0)
	var req_yaw_rate := clampf(float(opts.get("spin_yaw_rate_rad_s", 2.0)), 0.5, 4.0)
	var spin_yaw_rate := minf(req_yaw_rate, 0.85 * max_wheel_speed_m_s / half_track_m)

	var e03_straight_lines: PackedStringArray = PackedStringArray()
	var e03_spin_lines: PackedStringArray = PackedStringArray()
	var e03_combined_lines: PackedStringArray = PackedStringArray()

	var run_e03_trial := func(
		is_spin: bool,
		target_val: float,
		cmd_v_m_s: float,
		cmd_w_rad_s: float,
		t_ms_offset: int,
		seq_offset: int,
		enc_offset: Vector2i
	) -> Dictionary:
		var trial_lines: PackedStringArray = PackedStringArray()
		var shaper_v := 0.0
		var shaper_w := 0.0
		var pi_int_l := 0.0
		var pi_int_r := 0.0
		var pi_out_l := 0.0
		var pi_out_r := 0.0
		var prev_duty_lr := Vector2.ZERO
		var vx := 0.0
		var vy := 0.0
		var wz := 0.0
		var dist_m := 0.0
		var yaw_rad := 0.0
		var e_acc := Vector2.ZERO
		var e_cnt := Vector2i.ZERO
		var prev_e_cnt := Vector2i.ZERO
		var last_meas_rpm_l := 0.0
		var last_meas_rpm_r := 0.0
		var settling := false
		var settle_ticks_left := int(roundf(2.0 * float(control_hz)))
		var max_ticks := int(roundf(15.0 * float(control_hz)))
		var seq_local := 0
		var brake_allow := (cmd_w_rad_s * cmd_w_rad_s / (2.0 * max_yaw_accel)) if is_spin else (cmd_v_m_s * cmd_v_m_s / (2.0 * max_brake_m_s2))
		var stop_at := maxf(0.0, target_val - brake_allow)

		for ti in range(max_ticks):
			if not settling:
				if (absf(yaw_rad) >= stop_at) if is_spin else (dist_m >= stop_at):
					settling = true
			else:
				settle_ticks_left -= 1
				if (absf(last_meas_rpm_l) < 2.0 and absf(last_meas_rpm_r) < 2.0 and ti > 20) or settle_ticks_left <= 0:
					break

			var req_v := 0.0 if settling else cmd_v_m_s
			var req_w := 0.0 if settling else cmd_w_rad_s
			var fastest := absf(req_v) + half_track_m * absf(req_w)
			if fastest > max_wheel_speed_m_s and fastest > 1e-9:
				var sc := max_wheel_speed_m_s / fastest
				req_v *= sc
				req_w *= sc

			var slowing := (req_v * shaper_v < 0.0) or (absf(req_v) < absf(shaper_v))
			var v_step := (max_brake_m_s2 if slowing else max_accel_m_s2) * dt
			var w_step := max_yaw_accel * dt
			var dv := clampf(req_v - shaper_v, -v_step, v_step)
			var dw := clampf(req_w - shaper_w, -w_step, w_step)
			var load := absf(dv) / maxf(1e-9, v_step) + absf(dw) / maxf(1e-9, w_step)
			if load > 1.0:
				dv /= load
				dw /= load
			shaper_v += dv
			shaper_w += dw
			var fast_n := absf(shaper_v) + half_track_m * absf(shaper_w)
			if fast_n > max_wheel_speed_m_s and fast_n > 1e-9:
				var scn := max_wheel_speed_m_s / fast_n
				shaper_v *= scn
				shaper_w *= scn

			var tgt_rpm_l := ((shaper_v - half_track_m * shaper_w) / wheel_r_m) * rad_s_to_rpm
			var tgt_rpm_r := ((shaper_v + half_track_m * shaper_w) / wheel_r_m) * rad_s_to_rpm

			var des_l := 0.0
			if absf(tgt_rpm_l) <= 1e-9:
				pi_int_l = 0.0
			else:
				var err_l := tgt_rpm_l - last_meas_rpm_l
				var ff_l := kff_l * tgt_rpm_l + (db_l if tgt_rpm_l > 0.0 else -db_l)
				var cand_l := pi_int_l + ki * err_l * dt
				var unsat_l := ff_l + kp * err_l + cand_l
				if (unsat_l > 1.0 and err_l > 0.0) or (unsat_l < -1.0 and err_l < 0.0):
					cand_l = pi_int_l
				pi_int_l = cand_l
				des_l = clampf(ff_l + kp * err_l + pi_int_l, -1.0, 1.0)
			pi_out_l = clampf(des_l, pi_out_l - max_slew * dt, pi_out_l + max_slew * dt)

			var des_r := 0.0
			if absf(tgt_rpm_r) <= 1e-9:
				pi_int_r = 0.0
			else:
				var err_r := tgt_rpm_r - last_meas_rpm_r
				var ff_r := kff_r * tgt_rpm_r + (db_r if tgt_rpm_r > 0.0 else -db_r)
				var cand_r := pi_int_r + ki * err_r * dt
				var unsat_r := ff_r + kp * err_r + cand_r
				if (unsat_r > 1.0 and err_r > 0.0) or (unsat_r < -1.0 and err_r < 0.0):
					cand_r = pi_int_r
				pi_int_r = cand_r
				des_r = clampf(ff_r + kp * err_r + pi_int_r, -1.0, 1.0)
			pi_out_r = clampf(des_r, pi_out_r - max_slew * dt, pi_out_r + max_slew * dt)

			var pwm_l := roundf(pi_out_l * 65535.0) / 65535.0
			var pwm_r := roundf(pi_out_r * 65535.0) / 65535.0
			var v_norm := clampf(0.5 * (pwm_l + pwm_r), -1.0, 1.0)
			var w_norm := clampf(0.5 * (pwm_r - pwm_l), -1.0, 1.0)

			var dyn := RobotDynamics.wheel_commands_to_forces(
				c, v_norm, w_norm, vx, wz, mu_eff, hw_noise, {
					"current_lat_m_s": vy,
					"prev_duty_l": prev_duty_lr.x,
					"prev_duty_r": prev_duty_lr.y,
					"dt": dt,
				}
			)
			prev_duty_lr = Vector2(float(dyn.get("lagged_duty_l", 0.0)), float(dyn.get("lagged_duty_r", 0.0)))
			energy_mwh = RobotDynamics.step_energy_mwh(energy_mwh, float(dyn.get("power_w", 0.0)), dt)
			thermal_dt_c = RobotDynamics.step_thermal_delta_c(
				thermal_dt_c, float(dyn.get("left_current_a", 0.0)), float(dyn.get("right_current_a", 0.0)), r_arm, dt
			)

			var fwd_f := float(dyn.get("forward_force_n", 0.0))
			var yaw_t := float(dyn.get("yaw_torque_nm", 0.0))
			var roll_n := c.rolling_resistance_coeff * total_mass * RobotConfig.G_MPS2 * tanh(vx / 0.03)
			if absf(pwm_l) < 1e-4 and absf(pwm_r) < 1e-4 and absf(vx) < 0.04:
				fwd_f -= vx * total_mass * 16.0
			if absf(pwm_l - pwm_r) < 1e-4 and absf(wz) < 0.08:
				yaw_t -= wz * 0.25
			var lat_cap := float(dyn.get("lat_cap_total_n", mu_eff * c.driven_weight_fraction * total_mass * RobotConfig.G_MPS2))
			var lat_f := clampf(-vy * total_mass * 28.0, -lat_cap, lat_cap)
			vx = (vx + ((fwd_f - roll_n) / total_mass + vy * wz) * dt) * maxf(0.0, 1.0 - 0.05 * dt)
			vy = (vy + (lat_f / total_mass - vx * wz) * dt) * maxf(0.0, 1.0 - 0.05 * dt)
			wz = (wz + (yaw_t / yaw_inertia) * dt) * maxf(0.0, 1.0 - 0.15 * dt)
			dist_m += vx * dt
			yaw_rad += wz * dt

			var w_enc_l := float(dyn.get("omega_enc_l", 0.0))
			var w_enc_r := float(dyn.get("omega_enc_r", 0.0))
			e_acc.x += (w_enc_l * dt / TAU) * float(cpr_x1)
			e_acc.y += (w_enc_r * dt / TAU) * float(cpr_x1)
			var n_cnt := Vector2i(int(floor(e_acc.x)), int(floor(e_acc.y)))
			var dc_tick := n_cnt - e_cnt
			e_cnt = n_cnt
			last_meas_rpm_l = (float(dc_tick.x) / float(cpr_x1) / dt) * 60.0
			last_meas_rpm_r = (float(dc_tick.y) / float(cpr_x1) / dt) * 60.0

			if ti % log_every == 0:
				var log_dt := dt * float(log_every)
				var dc_log := e_cnt - prev_e_cnt
				var log_rpm_l := (float(dc_log.x) / float(cpr_x1) / log_dt) * 60.0 if ti > 0 else 0.0
				var log_rpm_r := (float(dc_log.y) / float(cpr_x1) / log_dt) * 60.0 if ti > 0 else 0.0
				prev_e_cnt = e_cnt
				var line_s := _make_telemetry_v1_line(
					seq_local, ti * 5, "DRIVE",
					e_cnt.x, e_cnt.y,
					tgt_rpm_l, tgt_rpm_r,
					pwm_l, pwm_r,
					log_rpm_l, log_rpm_r,
					float(dyn.get("left_current_a", 0.0)), float(dyn.get("right_current_a", 0.0)),
					float(dyn.get("bus_v", source_v)), 310
				)
				trial_lines.append(line_s)
				var line_comb := _make_telemetry_v1_line(
					seq_offset + seq_local, t_ms_offset + ti * 5, "DRIVE",
					enc_offset.x + e_cnt.x, enc_offset.y + e_cnt.y,
					tgt_rpm_l, tgt_rpm_r,
					pwm_l, pwm_r,
					log_rpm_l, log_rpm_r,
					float(dyn.get("left_current_a", 0.0)), float(dyn.get("right_current_a", 0.0)),
					float(dyn.get("bus_v", source_v)), 310
				)
				e03_combined_lines.append(line_comb)
				seq_local += 1

		return {
			"lines": trial_lines,
			"distance_m": dist_m,
			"yaw_deg": rad_to_deg(yaw_rad),
			"duration_s": float(seq_local * log_every) * dt,
			"seq_end": seq_offset + seq_local,
			"t_ms_end": t_ms_offset + seq_local * log_every * 5,
			"enc_end": enc_offset + e_cnt,
		}

	var res_str: Dictionary = run_e03_trial.call(false, straight_len_m, straight_speed_m_s, 0.0, 0, 0, Vector2i.ZERO)
	e03_straight_lines = res_str["lines"] as PackedStringArray
	var res_spn: Dictionary = run_e03_trial.call(true, TAU * req_spin_revs, 0.0, spin_yaw_rate, int(res_str["t_ms_end"]) + 100, int(res_str["seq_end"]), res_str["enc_end"] as Vector2i)
	e03_spin_lines = res_spn["lines"] as PackedStringArray

	var e02_jsonl := "\n".join(e02_lines) + ("\n" if not e02_lines.is_empty() else "")
	var e03_straight_jsonl := "\n".join(e03_straight_lines) + ("\n" if not e03_straight_lines.is_empty() else "")
	var e03_spin_jsonl := "\n".join(e03_spin_lines) + ("\n" if not e03_spin_lines.is_empty() else "")
	var e03_jsonl := "\n".join(e03_combined_lines) + ("\n" if not e03_combined_lines.is_empty() else "")
	var e02_fit := fit_motor_calibration_from_jsonl(e02_jsonl)

	return {
		"ok": true,
		"schema": "arena-sim/virtual-e02-e03/1",
		"disclaimer": "SYNTHETIC / UNMEASURED virtual E02/E03 bench telemetry — verify on physical hardware before floor trials.",
		"e02_jsonl": e02_jsonl,
		"e03_straight_jsonl": e03_straight_jsonl,
		"e03_spin_jsonl": e03_spin_jsonl,
		"e03_jsonl": e03_jsonl,
		"e02_fit": e02_fit,
		"e02_record_count": e02_lines.size(),
		"e02_steps": steps,
		"e03_record_count": e03_combined_lines.size(),
		"e03_straight_distance_m": snappedf(float(res_str["distance_m"]), 0.0001),
		"e03_straight_yaw_deg": snappedf(float(res_str["yaw_deg"]), 0.01),
		"e03_straight_duration_s": snappedf(float(res_str["duration_s"]), 0.001),
		"e03_spin_yaw_deg": snappedf(float(res_spn["yaw_deg"]), 0.01),
		"e03_spin_distance_m": snappedf(float(res_spn["distance_m"]), 0.0001),
		"e03_spin_duration_s": snappedf(float(res_spn["duration_s"]), 0.001),
		"energy_mwh": snappedf(energy_mwh, 0.001),
		"thermal_delta_t_c": snappedf(thermal_dt_c, 0.01),
	}


static func fit_motor_calibration_side(records: Array, side: String) -> Dictionary:
	var k_idx := 0 if side.strip_edges().to_lower() == "left" else 1
	var side_name := "left" if k_idx == 0 else "right"
	# Contiguous segments with identical non-zero commanded duty (matching tools/bench/fit_motor.py)
	var raw_segs: Array[Dictionary] = []
	var cur_seg: Dictionary = {}
	for rec_v in records:
		if not (rec_v is Dictionary):
			continue
		var rec := rec_v as Dictionary
		var cmd_v: Variant = rec.get("cmd", null)
		var rpm_v: Variant = rec.get("rpm", null)
		if not (cmd_v is Array) or not (rpm_v is Array):
			continue
		var cmd_a := cmd_v as Array
		var rpm_a := rpm_v as Array
		if cmd_a.size() <= k_idx or rpm_a.size() <= k_idx:
			continue
		if not _is_finite_num(cmd_a[k_idx]) or not _is_finite_num(rpm_a[k_idx]):
			continue
		var duty := float(cmd_a[k_idx])
		if cur_seg.is_empty() or duty != float(cur_seg["duty"]):
			cur_seg = {"duty": duty, "records": []}
			raw_segs.append(cur_seg)
		(cur_seg["records"] as Array).append(rec)

	var segs: Array[Dictionary] = []
	for s in raw_segs:
		var sd := float(s["duty"])
		var srows: Array = s["records"] as Array
		if sd != 0.0 and srows.size() >= 4:
			segs.append(s)

	var points: Array = []
	var moving: Array = []
	for s in segs:
		var srows: Array = s["records"] as Array
		var half_idx := srows.size() / 2
		var rpm_sum := 0.0
		var tail_n := maxi(1, srows.size() - half_idx)
		for ri in range(half_idx, srows.size()):
			rpm_sum += float(((srows[ri] as Dictionary)["rpm"] as Array)[k_idx])
		var steady := rpm_sum / float(tail_n)
		var sd := float(s["duty"])
		points.append([sd, steady])
		if absf(steady) > 1e-6:
			moving.append([sd, steady])

	if moving.size() < 2:
		return {"ok": false, "side": side_name, "error": "need at least two duty steps with motion"}

	var n := float(moving.size())
	var sum_d := 0.0
	var sum_w := 0.0
	for pt in moving:
		sum_d += float(pt[0])
		sum_w += float(pt[1])
	var mean_d := sum_d / n
	var mean_w := sum_w / n
	var sxx := 0.0
	var sxy := 0.0
	for pt in moving:
		var dd := float(pt[0]) - mean_d
		var dw := float(pt[1]) - mean_w
		sxx += dd * dd
		sxy += dd * dw
	if sxx <= 1e-12:
		return {"ok": false, "side": side_name, "error": "duty steps have zero variance"}
	var k_fit := sxy / sxx
	if absf(k_fit) <= 1e-9:
		return {"ok": false, "side": side_name, "error": "fitted slope k_rpm_per_duty is near zero"}
	var intercept := mean_w - k_fit * mean_d
	var deadband := -intercept / k_fit
	var res_sq := 0.0
	for pt in moving:
		var err := float(pt[1]) - (k_fit * float(pt[0]) + intercept)
		res_sq += err * err
	var rms_res := sqrt(res_sq / n)

	var tau_s: Variant = null
	if not segs.is_empty():
		var seg0_rows: Array = segs[0]["records"] as Array
		var steady0 := float(points[0][1])
		var t0_ms := float((seg0_rows[0] as Dictionary).get("t_ms", 0.0))
		var target_rpm := 0.632 * steady0
		for row_v in seg0_rows:
			var row_d := row_v as Dictionary
			var r_val := float((row_d["rpm"] as Array)[k_idx])
			if absf(r_val) >= absf(target_rpm):
				tau_s = (float(row_d.get("t_ms", t0_ms)) - t0_ms) / 1000.0
				break

	var rounded_pts: Array = []
	for pt in points:
		rounded_pts.append([float(pt[0]), snappedf(float(pt[1]), 0.001)])

	return {
		"ok": true,
		"schema": MOTOR_CALIBRATION_SCHEMA,
		"side": side_name,
		"status": "least-squares fit to bench logs; not a validated motor model",
		"k_rpm_per_duty": snappedf(k_fit, 0.001),
		"deadband_duty": snappedf(deadband, 0.0001),
		"tau_s": snappedf(float(tau_s), 0.0001) if tau_s != null else null,
		"rms_residual_rpm": snappedf(rms_res, 0.001),
		"points": rounded_pts,
	}


static func fit_motor_calibration_from_jsonl(jsonl_text: String) -> Dictionary:
	var records: Array = []
	var vbat_sum := 0.0
	var vbat_n := 0
	for raw_line in jsonl_text.split("\n"):
		var line := raw_line.strip_edges()
		if line.is_empty():
			continue
		var parser := JSON.new()
		if parser.parse(line) != OK or not (parser.data is Dictionary):
			return {"ok": false, "error": "Invalid JSONL telemetry line in E02 log"}
		var rec := parser.data as Dictionary
		records.append(rec)
		if rec.has("vbat") and _is_finite_num(rec["vbat"]):
			vbat_sum += float(rec["vbat"])
			vbat_n += 1

	if records.is_empty():
		return {"ok": false, "error": "E02 JSONL log contains no telemetry records"}

	var left_fit := fit_motor_calibration_side(records, "left")
	var right_fit := fit_motor_calibration_side(records, "right")
	if not bool(left_fit.get("ok", false)) or not bool(right_fit.get("ok", false)):
		return {
			"ok": false,
			"error": "E02 least-squares fit failed (L: %s | R: %s)" % [
				str(left_fit.get("error", "ok")), str(right_fit.get("error", "ok"))
			],
			"left": left_fit,
			"right": right_fit,
		}

	var mean_vbat: Variant = snappedf(vbat_sum / float(vbat_n), 0.05) if vbat_n > 0 else null
	if mean_vbat != null:
		left_fit["bus_voltage_v"] = mean_vbat
		right_fit["bus_voltage_v"] = mean_vbat

	var paired_payload := {
		"schema": MOTOR_CALIBRATION_SCHEMA,
		"status": "least-squares fit to bench logs; not a validated motor model",
		"left": left_fit,
		"right": right_fit,
	}
	var parsed := _parse_motor_calibration_payload(paired_payload)
	if not bool(parsed.get("ok", false)):
		return parsed
	return {
		"ok": true,
		"schema": MOTOR_CALIBRATION_SCHEMA,
		"left": left_fit,
		"right": right_fit,
		"robot_patch": parsed["robot_patch"],
		"motor_calibration": parsed["motor_calibration"],
		"summary": str(parsed.get("summary", "")),
		"json": JSON.stringify(paired_payload, "  "),
	}
