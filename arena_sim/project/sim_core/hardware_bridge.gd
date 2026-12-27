class_name HardwareBridge
extends RefCounted

## Hardware bench calibration import (caliper-bench/1 and tools/bench/fit_motor.py
## motor-calibration/v1) and Pico 2 firmware parameter export mapped 1:1 to
## firmware/pico2/config.py constants (read-only reference — never mutates firmware/).

const FIRMWARE_PARAMS_SCHEMA := "arena-sim/firmware-params/1"
const CALIPER_BENCH_SCHEMA := "caliper-bench/1"
const MOTOR_CALIBRATION_SCHEMA := "motor-calibration/v1"
const MAX_IMPORT_BYTES := 10 * 1024 * 1024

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


static func is_telemetry_v1_record(d: Dictionary) -> bool:
	return d.has("v") and _is_finite_num(d["v"]) and int(d["v"]) == 1 and is_equal_approx(float(d["v"]), 1.0)


static func sanitize_echo_token(raw: String, max_len: int = 64) -> String:
	if max_len <= 0 or raw.is_empty():
		return ""
	var n := raw.length()
	var i := 0
	while i < n:
		var cp0 := raw.unicode_at(i)
		if cp0 <= 32 or cp0 == 127:
			i += 1
		else:
			break
	if i >= n:
		return ""
	var parts := PackedStringArray()
	while i < n and parts.size() < max_len:
		var cp := raw.unicode_at(i)
		if cp < 32 or cp == 127:
			parts.append(" ")
		else:
			parts.append(raw[i])
		i += 1
	return "".join(parts).strip_edges()


static func clamp_toast_text(raw: String, max_len: int = 240) -> String:
	if max_len <= 0 or raw.is_empty():
		return ""
	var n := raw.length()
	var start_i := 0
	while start_i < n:
		var cp0 := raw.unicode_at(start_i)
		if cp0 <= 32 or cp0 == 127:
			start_i += 1
		else:
			break
	if start_i >= n:
		return ""
	var end_i := n
	while end_i > start_i:
		var cp1 := raw.unicode_at(end_i - 1)
		if cp1 <= 32 or cp1 == 127:
			end_i -= 1
		else:
			break
	var trimmed_len := end_i - start_i
	var truncated := trimmed_len > max_len
	if truncated and max_len < 3:
		return ".".repeat(max_len)
	var take_len := (max_len - 3) if truncated else trimmed_len
	var parts := PackedStringArray()
	for i in range(start_i, start_i + take_len):
		var cp := raw.unicode_at(i)
		if cp < 32 or cp == 127:
			parts.append(" ")
		else:
			parts.append(raw[i])
	if truncated:
		return "".join(parts) + "..."
	return "".join(parts)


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


static func classify_telemetry_jsonl(text: String) -> String:
	if text.length() > MAX_IMPORT_BYTES:
		return ""
	var parser := JSON.new()
	var pos := 0
	var n := text.length()
	while pos < n:
		var nl := text.find("\n", pos)
		var raw_ln := text.substr(pos, nl - pos) if nl >= 0 else text.substr(pos)
		pos = (nl + 1) if nl >= 0 else n
		var line := raw_ln.strip_edges()
		if line.is_empty():
			continue
		if parser.parse(line) != OK or not (parser.data is Dictionary):
			return ""
		var d := parser.data as Dictionary
		var has_v := d.has("v")
		var is_v1 := is_telemetry_v1_record(d)
		if is_v1 and str(d.get("log", "")) == "mission":
			return "mission_log_v1"
		var mode_u := str(d.get("mode", "")).strip_edges().to_upper()
		if is_v1 or (not has_v and mode_u.is_empty()):
			if mode_u == "IDLE":
				continue
			if mode_u == "DRIVE":
				return "e03_drive_jsonl"
			if mode_u == "BENCH" or (mode_u.is_empty() and ((d.has("cmd") and d.has("rpm")) or (d.has("duty_l") and d.has("rpm_l")))):
				return "e02_telemetry_jsonl"
		return ""
	return ""


static func apply_e02_telemetry_jsonl(cleaned: String, current_cfg: RobotConfig = null) -> Dictionary:
	var fit_res := HardwareBridgeVirtualBench.fit_motor_calibration_from_jsonl(cleaned)
	if not bool(fit_res.get("ok", false)):
		return fit_res
	var e02_patch: Dictionary = (fit_res.get("robot_patch", {}) as Dictionary).duplicate(true)
	var e02_mc: Dictionary = (fit_res.get("motor_calibration", {}) as Dictionary).duplicate(true)
	if e02_mc.has("robot_config_patch") and (e02_mc["robot_config_patch"] is Dictionary):
		var lr_ep := e02_mc["robot_config_patch"] as Dictionary
		for lr_k in lr_ep.keys():
			e02_patch[lr_k] = lr_ep[lr_k]
	if not e02_patch.is_empty() and current_cfg != null:
		var probe_e02_res := RobotConfig.from_dict(current_cfg.to_dict(), null)
		var probe_e02 := probe_e02_res.get("config", null) as RobotConfig
		if probe_e02 != null:
			var check_e02 := probe_e02.apply_patch(e02_patch)
			if not bool(check_e02.get("ok", false)):
				return {"ok": false, "error": "Invalid E02 fitted motor patch: %s" % str(check_e02.get("error", "rejected"))}
	return {
		"ok": true,
		"error": "",
		"schema": MOTOR_CALIBRATION_SCHEMA,
		"source_kind": "e02_telemetry_jsonl",
		"robot_patch": e02_patch,
		"motor_calibration": e02_mc,
		"obstacle_size_in": null,
		"summary": "E02 telemetry-v1 auto-fit: %s" % str(fit_res.get("summary", "")),
		"left": fit_res.get("left", {}),
		"right": fit_res.get("right", {}),
	}


static func parse_caliper_or_bench_json(json_text: String, current_cfg: RobotConfig = null) -> Dictionary:
	if json_text.length() > MAX_IMPORT_BYTES:
		return {"ok": false, "error": "Bench/caliper JSON exceeds 10 MiB safety limit"}
	var cleaned := json_text.strip_edges()
	if cleaned.is_empty():
		return {"ok": false, "error": "Bench/caliper JSON text cannot be empty"}

	var json := JSON.new()
	if json.parse(cleaned) != OK:
		var j_kind := classify_telemetry_jsonl(cleaned)
		if j_kind == "e03_drive_jsonl":
			return {
				"ok": false,
				"error": "Detected E03 DRIVE telemetry-v1 log (mode='DRIVE'). Use Load File (.json/.jsonl), Auto-Import Editor Text, or window.__ARENA_SIM__.importE03DriveJsonl() to analyze E03 floor odometry.",
			}
		if j_kind == "e02_telemetry_jsonl":
			return apply_e02_telemetry_jsonl(cleaned, current_cfg)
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


# ---------------------------------------------------------------------------
# CAD / STL / SVG / DXF / Fit-Report delegates -> HardwareBridgeCadExport
# ---------------------------------------------------------------------------

static func build_deck_geometry(cfg: RobotConfig) -> Dictionary:
	return HardwareBridgeCadExport.build_deck_geometry(cfg)


static func format_deck_drill_svg(cfg: RobotConfig) -> String:
	return HardwareBridgeCadExport.format_deck_drill_svg(cfg)


static func format_pico2_wiring_svg(cfg: RobotConfig) -> String:
	return HardwareBridgeCadExport.format_pico2_wiring_svg(cfg)


static func build_deck_stl_bytes(cfg: RobotConfig, hole_segments: int = 16) -> PackedByteArray:
	return HardwareBridgeCadExport.build_deck_stl_bytes(cfg, hole_segments)


static func build_deck_stl_base64(cfg: RobotConfig, hole_segments: int = 16) -> String:
	return HardwareBridgeCadExport.build_deck_stl_base64(cfg, hole_segments)


static func build_caster_riser_stl_bytes(cfg: RobotConfig, hole_segments: int = 16) -> PackedByteArray:
	return HardwareBridgeCadExport.build_caster_riser_stl_bytes(cfg, hole_segments)


static func build_caster_riser_stl_base64(cfg: RobotConfig, hole_segments: int = 16) -> String:
	return HardwareBridgeCadExport.build_caster_riser_stl_base64(cfg, hole_segments)


static func build_scoop_bracket_stl_bytes(cfg: RobotConfig, hole_segments: int = 16) -> PackedByteArray:
	return HardwareBridgeCadExport.build_scoop_bracket_stl_bytes(cfg, hole_segments)


static func build_scoop_bracket_stl_base64(cfg: RobotConfig, hole_segments: int = 16) -> String:
	return HardwareBridgeCadExport.build_scoop_bracket_stl_base64(cfg, hole_segments)


static func verify_stl_watertight(stl_bytes: PackedByteArray) -> Dictionary:
	return HardwareBridgeCadExport.verify_stl_watertight(stl_bytes)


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
	return HardwareBridgeCadExport.format_deck_dxf_r12(cfg)


static func build_deck_fit_report_dict(cfg: RobotConfig) -> Dictionary:
	return HardwareBridgeCadExport.build_deck_fit_report_dict(cfg)


static func format_deck_fit_report_json(cfg: RobotConfig) -> String:
	return HardwareBridgeCadExport.format_deck_fit_report_json(cfg)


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
		"- [ ] Analyze E03 `\"mode\":\"DRIVE\"` floor JSONL via `Save & RL` -> `Load File (.json/.jsonl)` or `Auto-Import Editor Text` (web also supports drag-and-drop with `#import-error-toast` error feedback) or `window.__ARENA_SIM__.importE03DriveJsonl(jsonlText, opts)` (`reference_yaw_deg`, `apply_suggested_track`; `suggested_track_mm` requires `|spin| > 45 deg`, `|ref| > 45 deg`, and same sign, skipped with `track_apply_reason='out_of_range'` when outside `[120, 260] mm`). View readouts in `Swap Parts` -> `Workbench Calibration Overrides` -> `Show Bench Fit Editor` (`VirtualE02E03ResultLabel`), `get_diagnostics().virtual_e03_analysis`, and `window.__ARENA_SIM__.virtualE03Analysis` (`track_apply_reason`, `safety`, `seq_gaps`, `skipped_non_drive_records`).",
		"",
		"## 5. Additive MicroPython Parity Modules (Optional Bench Testing — Not Flashed)",
		"- [ ] Before copying onto Pico 2 flash, dry-run and stage the downloaded ZIP on your host machine: `python3 -B arena_sim/tools/pico2_bundle_cli.py --bundle pico2_flash_bundle.zip --stage-dir /tmp/pico2_stage` (runs `micropython_lint.py`, pure-constant AST checks on `*_sim_export.py`, and a synthetic `FakeHal` `main_v2` preflight + E02 + `main_v2.floor()` E03 + mission dry-run; pass `--skip-floor` to omit E03 or `--e03-log-out <path>` to save the E03 JSONL). Re-audit any staged folder later with `--verify-stage /tmp/pico2_stage`.",
		"- [ ] Use the idle-on-boot REPL entrypoint `firmware/pico2/main_v2.py` (leaves sealed `main.py` untouched): `import main_v2; main_v2.preflight(); main_v2.bench('both'); main_v2.floor('straight'); main_v2.mission(mode='route')` (or `mode='rl'` when `rl_policy_sim_export.py` is bundled).",
		"- [ ] `firmware/pico2/preflight_v2.py` (`run_bench_preflight`) verifies bus voltage, E-stop/driver-fault latch, forward encoder polarity under a brief low-duty nudge, ToF channels, `routes/*.rt`, and optional `rl_policy_sim_export.py`.",
		"- [ ] `firmware/pico2/runner_cal.py` (`CalibratedRunner`), `estimator_v2.py` (`EstimatorBoardV2`), and `mission_v2.py` (`MissionSessionV2` / `RlPolicyTrackerV2`) consume `config_sim_export.py`, `field_tables_sim_export.py`, `routes/*.rt`, and optional `rl_policy_sim_export.py` to emit `telemetry-v1` + `mission-log-v1` JSONL.",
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
	return HardwareBridgeVirtualBench.format_pico2_rl_policy_py(policy_spec)


static func run_virtual_bench_preflight(
	world: RulesetWorld,
	cfg: RobotConfig,
	mc: Variant = null,
	opts: Dictionary = {}
) -> Dictionary:
	return HardwareBridgeVirtualBench.run_virtual_bench_preflight(world, cfg, mc, opts)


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


static func run_virtual_e02_e03_bench(cfg: RobotConfig, opts: Dictionary = {}) -> Dictionary:
	return HardwareBridgeVirtualBench.run_virtual_e02_e03_bench(cfg, opts)


static func fit_motor_calibration_side(records: Array, side: String) -> Dictionary:
	return HardwareBridgeVirtualBench.fit_motor_calibration_side(records, side)


static func fit_motor_calibration_from_jsonl(jsonl_text: String) -> Dictionary:
	return HardwareBridgeVirtualBench.fit_motor_calibration_from_jsonl(jsonl_text)


static func analyze_e03_drive_jsonl(
	jsonl_text: String,
	cfg: RobotConfig,
	opts: Dictionary = {}
) -> Dictionary:
	return HardwareBridgeVirtualBench.analyze_e03_drive_jsonl(jsonl_text, cfg, opts)
