class_name RobotConfig
extends RefCounted

const SCHEMA := "robot-config/1"
const IN_TO_M := 0.0254
const M_TO_IN := 1.0 / 0.0254
const G_MPS2 := 9.81
const SIZING_BOX_LIMIT_IN := 10.0
const R01_MAX_START_CUBE_IN := 12.0
const PRELOAD_TIRE_FRONT_OVERHANG_IN := 1.34
const HISTORICAL_STEP_SHAFT_L_MM := 22.0
const MOTOR_GAP_MIN_MM := 8.0
const DEFAULT_UTURN_RADIUS_IN := 7.5
const USABLE_SPEED_FRACTION := 0.8
const USABLE_LATERAL_FRACTION := 0.7

const CHASSIS_PRESETS := {
	"square_10in": {
		"chassis_shape": "square",
		"chassis_width_in": 10.0,
		"chassis_length_in": 10.0,
		"deck_height_mm": 28.6,
		"chassis_mass_kg": 0.32,
	},
	"round_10in": {
		"chassis_shape": "round",
		"chassis_width_in": 10.0,
		"chassis_length_in": 10.0,
		"deck_height_mm": 28.6,
		"chassis_mass_kg": 0.29,
	},
	"round_8_5in": {
		"chassis_shape": "round",
		"chassis_width_in": 8.5,
		"chassis_length_in": 8.5,
		"deck_height_mm": 28.6,
		"chassis_mass_kg": 0.25,
	},
	"square_8_5in": {
		"chassis_shape": "square",
		"chassis_width_in": 8.5,
		"chassis_length_in": 8.5,
		"deck_height_mm": 28.6,
		"chassis_mass_kg": 0.27,
	},
	"custom": {},
}

const MOTOR_PRESETS := {
	"pololu_4754_70to1": {
		"motor_voltage_v": 12.0,
		"motor_no_load_rpm": 150.0,
		"motor_stall_kg_cm": 27.0,
		"motor_stall_a": 5.5,
		"motor_no_load_a": 0.2,
		"motor_mass_g": 205.0,
		"motor_gear_ratio": 70.0,
		"motor_d_mm": 37.0,
		"motor_l_mm": 70.0,
		"motor_shaft_d_mm": 6.0,
		"motor_shaft_l_mm": 16.0,
		"motor_output_cpr": 4480,
		"k_rpm_per_duty_l": 0.0,
		"k_rpm_per_duty_r": 0.0,
		"deadband_duty_l": 0.0,
		"deadband_duty_r": 0.0,
		"tau_s_l": 0.0,
		"tau_s_r": 0.0,
	},
	"high_speed_50to1": {
		"motor_voltage_v": 12.0,
		"motor_no_load_rpm": 200.0,
		"motor_stall_kg_cm": 19.0,
		"motor_stall_a": 5.5,
		"motor_no_load_a": 0.2,
		"motor_mass_g": 200.0,
		"motor_gear_ratio": 50.0,
		"motor_d_mm": 37.0,
		"motor_l_mm": 68.0,
		"motor_shaft_d_mm": 6.0,
		"motor_shaft_l_mm": 16.0,
		"motor_output_cpr": 3200,
		"k_rpm_per_duty_l": 0.0,
		"k_rpm_per_duty_r": 0.0,
		"deadband_duty_l": 0.0,
		"deadband_duty_r": 0.0,
		"tau_s_l": 0.0,
		"tau_s_r": 0.0,
	},
	"high_torque_100to1": {
		"motor_voltage_v": 12.0,
		"motor_no_load_rpm": 100.0,
		"motor_stall_kg_cm": 38.0,
		"motor_stall_a": 5.5,
		"motor_no_load_a": 0.2,
		"motor_mass_g": 215.0,
		"motor_gear_ratio": 100.0,
		"motor_d_mm": 37.0,
		"motor_l_mm": 73.0,
		"motor_shaft_d_mm": 6.0,
		"motor_shaft_l_mm": 16.0,
		"motor_output_cpr": 6400,
		"k_rpm_per_duty_l": 0.0,
		"k_rpm_per_duty_r": 0.0,
		"deadband_duty_l": 0.0,
		"deadband_duty_r": 0.0,
		"tau_s_l": 0.0,
		"tau_s_r": 0.0,
	},
	"custom": {},
}

const WHEEL_PRESETS := {
	"80mm_rubber": {
		"wheel_diameter_mm": 80.0,
		"wheel_width_mm": 13.5,
		"wheel_mass_g": 36.0,
		"hub_offset_mm": 21.1,
		"surface_mu": 0.35,
	},
	"60mm_high_grip": {
		"wheel_diameter_mm": 60.0,
		"wheel_width_mm": 14.0,
		"wheel_mass_g": 28.0,
		"hub_offset_mm": 21.1,
		"surface_mu": 0.55,
	},
	"90mm_wide": {
		"wheel_diameter_mm": 90.0,
		"wheel_width_mm": 22.0,
		"wheel_mass_g": 52.0,
		"hub_offset_mm": 23.5,
		"surface_mu": 0.42,
	},
	"custom": {},
}

const MECHANISM_PRESETS := {
	"fork_and_54mm_gate": {
		"mechanism_mass_kg": 0.26,
		"mechanism_length_extra_in": 0.0,
		"mechanism_height_in": 8.2,
		"has_pickup": true,
		"gate_travel_mm": 54.0,
		"lift_max_force_n": 18.0,
		"intake_width_mm": 126.0,
		"mechanism_com_x_m": 0.032,
		"mechanism_com_y_m": 0.075,
	},
	"compliant_roller_scoop": {
		"mechanism_mass_kg": 0.32,
		"mechanism_length_extra_in": 0.0,
		"mechanism_height_in": 6.5,
		"has_pickup": true,
		"gate_travel_mm": 0.0,
		"lift_max_force_n": 20.0,
		"intake_width_mm": 152.0,
		"mechanism_com_x_m": 0.038,
		"mechanism_com_y_m": 0.060,
	},
	"beveled_wedge_roller_scoop": {
		"mechanism_mass_kg": 0.34,
		"mechanism_length_extra_in": 0.0,
		"mechanism_height_in": 6.4,
		"has_pickup": true,
		"gate_travel_mm": 54.0,
		"lift_max_force_n": 20.0,
		"intake_width_mm": 152.0,
		"mechanism_com_x_m": 0.040,
		"mechanism_com_y_m": 0.055,
	},
	"bore_mandrel_fork": {
		"mechanism_mass_kg": 0.28,
		"mechanism_length_extra_in": 0.0,
		"mechanism_height_in": 8.2,
		"has_pickup": true,
		"gate_travel_mm": 54.0,
		"lift_max_force_n": 19.0,
		"intake_width_mm": 126.0,
		"mechanism_com_x_m": 0.034,
		"mechanism_com_y_m": 0.072,
	},
	"none_race_only": {
		"mechanism_mass_kg": 0.0,
		"mechanism_length_extra_in": 0.0,
		"mechanism_height_in": 3.5,
		"has_pickup": false,
		"gate_travel_mm": 0.0,
		"lift_max_force_n": 0.0,
		"intake_width_mm": 0.0,
		"mechanism_com_x_m": 0.0,
		"mechanism_com_y_m": 0.0,
	},
}

const SENSOR_PRESETS := {
	"tof_5ray_plus_cam": {
		"sensor_mass_kg": 0.09,
		"tof_ray_count": 5,
		"has_camera": true,
		"has_reflectance": true,
		"sensor_height_in": 4.5,
	},
	"tof_9ray_wide_plus_cam": {
		"sensor_mass_kg": 0.13,
		"tof_ray_count": 9,
		"has_camera": true,
		"has_reflectance": true,
		"sensor_height_in": 4.8,
	},
	"reflectance_and_cam_only": {
		"sensor_mass_kg": 0.06,
		"tof_ray_count": 0,
		"has_camera": true,
		"has_reflectance": true,
		"sensor_height_in": 4.2,
	},
}

const PRESET_MAP := {
	"chassis_id": CHASSIS_PRESETS,
	"motor_id": MOTOR_PRESETS,
	"wheel_id": WHEEL_PRESETS,
	"mechanism_id": MECHANISM_PRESETS,
	"sensor_suite_id": SENSOR_PRESETS,
}

# [field, kind ("pos" | "nonneg" | "range"), min_val, max_val]
const FLOAT_VALIDATION_RULES := [
	["chassis_width_in", "range", 2.0, 24.0],
	["chassis_length_in", "range", 2.0, 24.0],
	["deck_height_mm", "range", 5.0, 150.0],
	["chassis_mass_kg", "pos", 0.0, 25.0],
	["electronics_mass_kg", "nonneg", 0.0, 10.0],
	["motor_voltage_v", "pos", 0.0, 48.0],
	["source_voltage_v", "pos", 0.0, 48.0],
	["source_resistance_ohm", "nonneg", 0.0, 20.0],
	["driver_current_limit_a", "pos", 0.0, 50.0],
	["motor_no_load_rpm", "pos", 0.0, 5000.0],
	["motor_stall_kg_cm", "pos", 0.0, 500.0],
	["motor_stall_a", "pos", 0.0, 100.0],
	["motor_mass_g", "pos", 0.0, 2000.0],
	["motor_gear_ratio", "pos", 0.0, 1000.0],
	["motor_d_mm", "pos", 0.0, 150.0],
	["motor_l_mm", "pos", 0.0, 250.0],
	["motor_shaft_d_mm", "pos", 0.0, 40.0],
	["motor_shaft_l_mm", "pos", 0.0, 80.0],
	["wheel_diameter_mm", "range", 10.0, 250.0],
	["wheel_width_mm", "range", 2.0, 80.0],
	["wheel_mass_g", "pos", 0.0, 1000.0],
	["track_mm", "range", 40.0, 500.0],
	["hub_offset_mm", "nonneg", 0.0, 100.0],
	["surface_mu", "range", 0.01, 2.5],
	["driven_weight_fraction", "range", 0.1, 1.0],
	["rolling_resistance_coeff", "nonneg", 0.0, 0.5],
	["mechanism_mass_kg", "nonneg", 0.0, 10.0],
	["mechanism_length_extra_in", "range", -4.0, 12.0],
	["mechanism_height_in", "pos", 0.0, 24.0],
	["gate_travel_mm", "nonneg", 0.0, 200.0],
	["lift_max_force_n", "nonneg", 0.0, 200.0],
	["intake_width_mm", "nonneg", 0.0, 300.0],
	["mechanism_com_x_m", "range", -0.5, 0.5],
	["mechanism_com_y_m", "range", -0.2, 0.5],
	["sensor_mass_kg", "nonneg", 0.0, 5.0],
	["sensor_height_in", "pos", 0.0, 24.0],
	["uturn_radius_in", "pos", 0.0, 48.0],
	["k_rpm_per_duty_l", "nonneg", 0.0, 5000.0],
	["k_rpm_per_duty_r", "nonneg", 0.0, 5000.0],
	["deadband_duty_l", "range", -0.5, 0.95],
	["deadband_duty_r", "range", -0.5, 0.95],
	["tau_s_l", "nonneg", 0.0, 10.0],
	["tau_s_r", "nonneg", 0.0, 10.0],
]

const STRING_FIELDS := [
	"chassis_id",
	"chassis_shape",
	"motor_id",
	"wheel_id",
	"mechanism_id",
	"sensor_suite_id",
]

const BOOL_FIELDS := [
	"has_pickup",
	"has_camera",
	"has_reflectance",
	"has_pocket_sensor",
]

const INT_FIELDS := [
	"motor_output_cpr",
	"tof_ray_count",
]

const FLOAT_FIELDS := [
	"chassis_width_in",
	"chassis_length_in",
	"deck_height_mm",
	"chassis_mass_kg",
	"electronics_mass_kg",
	"motor_voltage_v",
	"source_voltage_v",
	"source_resistance_ohm",
	"driver_current_limit_a",
	"motor_no_load_rpm",
	"motor_stall_kg_cm",
	"motor_stall_a",
	"motor_no_load_a",
	"motor_mass_g",
	"motor_gear_ratio",
	"motor_d_mm",
	"motor_l_mm",
	"motor_shaft_d_mm",
	"motor_shaft_l_mm",
	"wheel_diameter_mm",
	"wheel_width_mm",
	"wheel_mass_g",
	"track_mm",
	"hub_offset_mm",
	"surface_mu",
	"driven_weight_fraction",
	"rolling_resistance_coeff",
	"mechanism_mass_kg",
	"mechanism_length_extra_in",
	"mechanism_height_in",
	"gate_travel_mm",
	"lift_max_force_n",
	"intake_width_mm",
	"mechanism_com_x_m",
	"mechanism_com_y_m",
	"sensor_mass_kg",
	"sensor_height_in",
	"uturn_radius_in",
	"k_rpm_per_duty_l",
	"k_rpm_per_duty_r",
	"deadband_duty_l",
	"deadband_duty_r",
	"tau_s_l",
	"tau_s_r",
]

var chassis_id: String = "square_10in"
var chassis_shape: String = "square"
var chassis_width_in: float = 10.0
var chassis_length_in: float = 10.0
var deck_height_mm: float = 28.6
var chassis_mass_kg: float = 0.32
var electronics_mass_kg: float = 0.20

var motor_id: String = "pololu_4754_70to1"
var motor_voltage_v: float = 12.0
var source_voltage_v: float = 12.0
var source_resistance_ohm: float = 0.25
var driver_current_limit_a: float = 5.5
var motor_no_load_rpm: float = 150.0
var motor_stall_kg_cm: float = 27.0
var motor_stall_a: float = 5.5
var motor_no_load_a: float = 0.2
var motor_mass_g: float = 205.0
var motor_gear_ratio: float = 70.0
var motor_d_mm: float = 37.0
var motor_l_mm: float = 70.0
var motor_shaft_d_mm: float = 6.0
var motor_shaft_l_mm: float = 16.0
var motor_output_cpr: int = 4480
var k_rpm_per_duty_l: float = 0.0
var k_rpm_per_duty_r: float = 0.0
var deadband_duty_l: float = 0.0
var deadband_duty_r: float = 0.0
var tau_s_l: float = 0.0
var tau_s_r: float = 0.0

var wheel_id: String = "80mm_rubber"
var wheel_diameter_mm: float = 80.0
var wheel_width_mm: float = 13.5
var wheel_mass_g: float = 36.0
var track_mm: float = 190.0
var hub_offset_mm: float = 21.1
var surface_mu: float = 0.35
var driven_weight_fraction: float = 0.8
var rolling_resistance_coeff: float = 0.03

var mechanism_id: String = "fork_and_54mm_gate"
var mechanism_mass_kg: float = 0.26
var mechanism_length_extra_in: float = 0.0
var mechanism_height_in: float = 8.2
var has_pickup: bool = true
var gate_travel_mm: float = 54.0
var lift_max_force_n: float = 18.0
var intake_width_mm: float = 126.0
var mechanism_com_x_m: float = 0.032
var mechanism_com_y_m: float = 0.075

var sensor_suite_id: String = "tof_5ray_plus_cam"
var sensor_mass_kg: float = 0.09
var tof_ray_count: int = 5
var has_camera: bool = true
var has_reflectance: bool = true
var has_pocket_sensor: bool = false
var sensor_height_in: float = 4.5

var uturn_radius_in: float = DEFAULT_UTURN_RADIUS_IN
var catalog_sha256: String = ""


static func default_config(catalog: ArenaCatalog) -> RobotConfig:
	var cfg := RobotConfig.new()
	if catalog != null and catalog.is_valid():
		cfg.catalog_sha256 = catalog.get_catalog_sha256()
		var motor_pub := catalog.get_motor_published()
		if not motor_pub.is_empty():
			cfg.motor_voltage_v = float(motor_pub.get("rated_v", 12.0))
			cfg.source_voltage_v = cfg.motor_voltage_v
			cfg.motor_no_load_rpm = float(motor_pub.get("no_load_rpm", 150.0))
			cfg.motor_stall_kg_cm = float(motor_pub.get("stall_kg_cm", 27.0))
			cfg.motor_stall_a = float(motor_pub.get("stall_a", 5.5))
			cfg.driver_current_limit_a = cfg.motor_stall_a
			cfg.motor_no_load_a = float(motor_pub.get("no_load_ma", 200.0)) * 0.001
			cfg.motor_mass_g = float(motor_pub.get("mass_g", 205.0))
			cfg.motor_gear_ratio = float(motor_pub.get("gear_ratio", 70.0))
			cfg.motor_d_mm = float(motor_pub.get("gearbox_d_mm", 37.0))
			cfg.motor_l_mm = float(motor_pub.get("gearbox_l_mm", 70.0))
			cfg.motor_shaft_d_mm = float(motor_pub.get("shaft_d_mm", 6.0))
			cfg.motor_shaft_l_mm = float(motor_pub.get("shaft_l_mm", 16.0))
			cfg.motor_output_cpr = int(motor_pub.get("output_cpr", 4480))
		var scoring := catalog.get_scoring()
		if scoring.has("uturn_radius_in"):
			cfg.uturn_radius_in = float(scoring.get("uturn_radius_in", DEFAULT_UTURN_RADIUS_IN))
	return cfg


static func list_chassis_presets() -> Array[String]:
	return ["square_10in", "round_10in", "round_8_5in", "square_8_5in", "custom"]


static func list_motor_presets() -> Array[String]:
	return ["pololu_4754_70to1", "high_speed_50to1", "high_torque_100to1", "custom"]


static func list_wheel_presets() -> Array[String]:
	return ["80mm_rubber", "60mm_high_grip", "90mm_wide", "custom"]


static func list_mechanism_presets() -> Array[String]:
	return [
		"fork_and_54mm_gate",
		"compliant_roller_scoop",
		"beveled_wedge_roller_scoop",
		"bore_mandrel_fork",
		"none_race_only",
	]


static func get_extended_mechanism_spec(mech_id: String, catalog: ArenaCatalog = null) -> Dictionary:
	if catalog != null and catalog.is_valid():
		var raw_root: Dictionary = catalog._data
		if raw_root.has("mechanisms_extended") and raw_root["mechanisms_extended"] is Dictionary:
			var ext_map: Dictionary = raw_root["mechanisms_extended"]
			if ext_map.has(mech_id) and ext_map[mech_id] is Dictionary:
				return (ext_map[mech_id] as Dictionary).duplicate(true)
	if MECHANISM_PRESETS.has(mech_id):
		var out: Dictionary = (MECHANISM_PRESETS[mech_id] as Dictionary).duplicate(true)
		out["id"] = mech_id
		out["bare_floor_capable"] = (mech_id == "beveled_wedge_roller_scoop" or mech_id == "bore_mandrel_fork")
		return out
	return {}


static func list_sensor_presets() -> Array[String]:
	return ["tof_5ray_plus_cam", "tof_9ray_wide_plus_cam", "reflectance_and_cam_only"]


func clone() -> RobotConfig:
	var copy := RobotConfig.new()
	copy._load_state_dict(_snapshot_state_dict())
	copy.catalog_sha256 = catalog_sha256
	return copy


func apply_patch(patch: Dictionary) -> Dictionary:
	if not (patch is Dictionary):
		return {"ok": false, "error": "Patch must be a Dictionary"}
	if patch.is_empty():
		return {"ok": true, "error": ""}

	var candidate := _snapshot_state_dict()
	var err := _apply_patch_to_state(candidate, patch)
	if not err.is_empty():
		return {"ok": false, "error": err}

	err = _validate_state_dict(candidate)
	if not err.is_empty():
		return {"ok": false, "error": err}

	_load_state_dict(candidate)
	return {"ok": true, "error": ""}


func to_dict() -> Dictionary:
	var out := _snapshot_state_dict()
	if not has_asymmetric_motor_calibration():
		out.erase("k_rpm_per_duty_l")
		out.erase("k_rpm_per_duty_r")
		out.erase("deadband_duty_l")
		out.erase("deadband_duty_r")
		out.erase("tau_s_l")
		out.erase("tau_s_r")
	if not has_pocket_sensor:
		out.erase("has_pocket_sensor")
	out["schema"] = SCHEMA
	out["catalog_sha256"] = catalog_sha256
	return out


static func from_dict(data: Dictionary, catalog: ArenaCatalog) -> Dictionary:
	if catalog == null or not catalog.is_valid():
		return {"ok": false, "config": null, "error": "ArenaCatalog must be valid"}
	if not (data is Dictionary):
		return {"ok": false, "config": null, "error": "Config payload must be a Dictionary"}
	if str(data.get("schema", "")) != SCHEMA:
		return {
			"ok": false,
			"config": null,
			"error": "Unexpected robot config schema '%s' (expected '%s')" % [str(data.get("schema", "")), SCHEMA],
		}

	var cfg := default_config(catalog)
	var candidate := cfg._snapshot_state_dict()
	var patch := data.duplicate(true)
	patch.erase("schema")
	patch.erase("catalog_sha256")
	patch.erase("gates")

	var required_preset_keys := ["chassis_id", "motor_id", "wheel_id", "mechanism_id", "sensor_suite_id"]
	for req_key in required_preset_keys:
		if not patch.has(req_key):
			return {"ok": false, "config": null, "error": "Missing required key '%s'" % req_key}

	var err := cfg._apply_patch_to_state(candidate, patch)
	if not err.is_empty():
		return {"ok": false, "config": null, "error": err}

	err = _validate_state_dict(candidate)
	if not err.is_empty():
		return {"ok": false, "config": null, "error": err}

	cfg._load_state_dict(candidate)
	return {"ok": true, "config": cfg, "error": ""}


func has_asymmetric_motor_calibration() -> bool:
	return (
		k_rpm_per_duty_l > 1e-6
		or k_rpm_per_duty_r > 1e-6
		or absf(deadband_duty_l) > 1e-6
		or absf(deadband_duty_r) > 1e-6
		or tau_s_l > 1e-6
		or tau_s_r > 1e-6
	)


func get_total_mass_kg() -> float:
	var motors_kg := 2.0 * (motor_mass_g * 0.001)
	var wheels_kg := 2.0 * (wheel_mass_g * 0.001)
	var pocket_sensor_kg := 0.008 if has_pocket_sensor else 0.0
	return chassis_mass_kg + electronics_mass_kg + motors_kg + wheels_kg + mechanism_mass_kg + sensor_mass_kg + pocket_sensor_kg


func evaluate_gates() -> Dictionary:
	var total_mass := get_total_mass_kg()
	var wheel_radius_m := (wheel_diameter_mm * 0.5) * 0.001
	var half_track_m := (track_mm * 0.5) * 0.001
	var deck_h_m := deck_height_mm * 0.001

	# CoM calculation in robot local frame (X forward, Y up, Z right)
	var motors_kg := 2.0 * (motor_mass_g * 0.001)
	var wheels_kg := 2.0 * (wheel_mass_g * 0.001)
	var weighted := Vector3.ZERO
	weighted += chassis_mass_kg * Vector3(0.0, deck_h_m + 0.008, 0.0)
	weighted += electronics_mass_kg * Vector3(-0.025, deck_h_m + 0.024, 0.0)
	weighted += motors_kg * Vector3(0.0, wheel_radius_m + 0.007, 0.0)
	weighted += wheels_kg * Vector3(0.0, wheel_radius_m, 0.0)
	weighted += mechanism_mass_kg * Vector3(mechanism_com_x_m, deck_h_m + mechanism_com_y_m, 0.0)
	weighted += sensor_mass_kg * Vector3(0.065, deck_h_m + 0.055, 0.0)
	var com_local_m := weighted / maxf(1e-6, total_mass)

	var overall_width_in := maxf(chassis_width_in, (track_mm + wheel_width_mm) * 0.001 * M_TO_IN)
	var overall_length_in := chassis_length_in + mechanism_length_extra_in
	var overall_height_in := maxf(mechanism_height_in, sensor_height_in) + (deck_height_mm - 28.6) * 0.001 * M_TO_IN
	var sizing_box_pass := (
		overall_width_in <= SIZING_BOX_LIMIT_IN + 1e-6
		and overall_length_in <= SIZING_BOX_LIMIT_IN + 1e-6
		and overall_height_in <= SIZING_BOX_LIMIT_IN + 1e-6
	)

	var motor_gap_mm := track_mm - 2.0 * hub_offset_mm - 2.0 * motor_l_mm
	var motor_gap_pass := motor_gap_mm >= MOTOR_GAP_MIN_MM - 1e-6

	# GM1 V3 R01 dual gates (additive; sizing_box_pass <= 10.0 in preserved identically)
	var preload_tire_overhang_in := PRELOAD_TIRE_FRONT_OVERHANG_IN if has_pickup else 0.0
	var gate_protrusion_in := 0.25 if (has_pickup and gate_travel_mm > 0.0) else 0.0
	var stowed_flag_height_in := (deck_height_mm + 96.0) * 0.001 * M_TO_IN
	var start_cube_width_in := overall_width_in
	var start_cube_length_in := overall_length_in + preload_tire_overhang_in + gate_protrusion_in
	var start_cube_height_in := maxf(overall_height_in, stowed_flag_height_in)
	var r01_max_start_cube_12in_pass := (
		start_cube_width_in <= R01_MAX_START_CUBE_IN + 1e-6
		and start_cube_length_in <= R01_MAX_START_CUBE_IN + 1e-6
		and start_cube_height_in <= R01_MAX_START_CUBE_IN + 1e-6
	)

	var r01_min_base_10x10x3_status := "QA01_COMPACT_STUDY"
	if chassis_shape == "square" and chassis_width_in >= 10.0 - 1e-6 and chassis_length_in >= 10.0 - 1e-6 and overall_height_in >= 3.0 - 1e-6:
		r01_min_base_10x10x3_status = "PASS"
	elif chassis_shape == "round" and chassis_width_in >= 10.0 - 1e-6 and chassis_length_in >= 10.0 - 1e-6:
		r01_min_base_10x10x3_status = "QA01_ROUND_10IN"

	var shaft_short_for_hub := motor_shaft_l_mm < hub_offset_mm - 0.5
	var shaft_protrudes_wheel := motor_shaft_l_mm > hub_offset_mm + 0.5 * wheel_width_mm
	var compact_track_conflict := track_mm < 202.0 and motor_l_mm >= 68.0
	var motor_hub_conflict := shaft_short_for_hub or shaft_protrudes_wheel or compact_track_conflict
	var conflict_tag := "CONFLICT" if motor_hub_conflict else "CLEARED"
	var d_shaft_conflict_note := "%s: Pololu #4754 D-shaft 16 mm (published) vs %.0f mm (historical STEP); shaft=%.1f mm, hub_offset=%.1f mm, track=%.1f mm, gap=%.1f mm." % [
		conflict_tag,
		HISTORICAL_STEP_SHAFT_L_MM,
		motor_shaft_l_mm,
		hub_offset_mm,
		track_mm,
		motor_gap_mm,
	]

	var no_load_omega := motor_no_load_rpm * TAU / 60.0
	var voltage_ratio := source_voltage_v / maxf(1e-6, motor_voltage_v)
	var max_wheel_speed_m_s := no_load_omega * wheel_radius_m * voltage_ratio

	var stall_torque_nm := motor_stall_kg_cm * 0.0980665
	var kt := stall_torque_nm / maxf(1e-6, motor_stall_a - motor_no_load_a)
	var max_current_a := minf(driver_current_limit_a, motor_stall_a * voltage_ratio)
	var motor_torque_nm := maxf(0.0, kt * (max_current_a - motor_no_load_a))
	var motor_force_per_wheel := motor_torque_nm / maxf(1e-6, wheel_radius_m)

	var normal_per_wheel := 0.5 * driven_weight_fraction * total_mass * G_MPS2
	var traction_per_wheel := surface_mu * normal_per_wheel
	var drive_force := 2.0 * minf(motor_force_per_wheel, traction_per_wheel)
	var rolling_force := rolling_resistance_coeff * total_mass * G_MPS2
	var wheel_inertia := 0.5 * (wheel_mass_g * 0.001) * wheel_radius_m * wheel_radius_m
	var m_eff := total_mass + 2.0 * wheel_inertia / maxf(1e-8, wheel_radius_m * wheel_radius_m)
	var max_accel_m_s2 := maxf(0.0, (drive_force - rolling_force) / maxf(1e-6, m_eff))

	var uturn_r_m := uturn_radius_in * IN_TO_M
	var usable_straight := USABLE_SPEED_FRACTION * max_wheel_speed_m_s
	var arc_limit := usable_straight * uturn_r_m / maxf(1e-6, uturn_r_m + half_track_m)
	var lateral_accel := USABLE_LATERAL_FRACTION * surface_mu * driven_weight_fraction * G_MPS2
	var lateral_limit := sqrt(maxf(0.0, lateral_accel * uturn_r_m))
	var tip_lateral_accel := G_MPS2 * half_track_m / maxf(0.01, com_local_m.y)
	var tip_limit := sqrt(maxf(0.0, tip_lateral_accel * uturn_r_m))
	var uturn_speed_limit_m_s := minf(minf(usable_straight, arc_limit), minf(lateral_limit, tip_limit))

	return {
		"sizing_box_pass": sizing_box_pass,
		"r01_max_start_cube_12in_pass": r01_max_start_cube_12in_pass,
		"r01_start_cube_width_in": start_cube_width_in,
		"r01_start_cube_length_in": start_cube_length_in,
		"r01_start_cube_height_in": start_cube_height_in,
		"r01_min_base_10x10x3_status": r01_min_base_10x10x3_status,
		"d_shaft_conflict_note": d_shaft_conflict_note,
		"motor_hub_conflict": motor_hub_conflict,
		"overall_width_in": overall_width_in,
		"overall_length_in": overall_length_in,
		"overall_height_in": overall_height_in,
		"motor_gap_mm": motor_gap_mm,
		"motor_gap_pass": motor_gap_pass,
		"total_mass_kg": total_mass,
		"com_local_m": com_local_m,
		"max_wheel_speed_m_s": max_wheel_speed_m_s,
		"max_accel_m_s2": max_accel_m_s2,
		"uturn_speed_limit_m_s": uturn_speed_limit_m_s,
	}


func to_mujoco_params(overrides: Dictionary = {}) -> Dictionary:
	var gates := evaluate_gates()
	var total_mass := float(gates["total_mass_kg"])
	var com: Vector3 = gates["com_local_m"]
	var wheel_radius_m := (wheel_diameter_mm * 0.5) * 0.001
	var track_m := track_mm * 0.001
	var half_track_m := track_m * 0.5
	var width_m := chassis_width_in * IN_TO_M
	var length_m := chassis_length_in * IN_TO_M
	var body_mass := total_mass - 2.0 * (motor_mass_g + wheel_mass_g) * 0.001
	var body_inertia := 0.0
	if chassis_shape == "round":
		body_inertia = (1.0 / 8.0) * body_mass * width_m * width_m
	else:
		body_inertia = (1.0 / 12.0) * body_mass * (width_m * width_m + length_m * length_m)
	var wheel_and_motor_inertia := 2.0 * ((motor_mass_g + wheel_mass_g) * 0.001) * half_track_m * half_track_m
	var wheel_inertia := 0.5 * (wheel_mass_g * 0.001) * wheel_radius_m * wheel_radius_m
	var pit_fixture_on := bool(overrides.get("pit_fixture_enabled", true))
	var tire_mass_g := clampf(float(overrides.get("tire_mass_g", 78.0)), 60.0, 160.0)
	var tire_ground_mu := clampf(float(overrides.get("tire_ground_mu", 0.65)), 0.35, 0.90)

	return {
		"chassis_id": chassis_id,
		"chassis_shape": chassis_shape,
		"chassis_width_m": width_m,
		"chassis_length_m": length_m,
		"deck_height_m": deck_height_mm * 0.001,
		"total_mass_kg": total_mass,
		"com_local_m": com,
		"com_height_m": com.y,
		"yaw_inertia_kg_m2": maxf(1e-4, body_inertia + wheel_and_motor_inertia),
		"wheel_inertia_kg_m2": maxf(1e-5, wheel_inertia),
		"motor_id": motor_id,
		"motor_rated_v": motor_voltage_v,
		"source_voltage_v": source_voltage_v,
		"driver_current_limit_a": driver_current_limit_a,
		"motor_no_load_omega_rad_s": motor_no_load_rpm * TAU / 60.0,
		"motor_stall_torque_nm": motor_stall_kg_cm * 0.0980665,
		"motor_stall_a": motor_stall_a,
		"motor_no_load_a": motor_no_load_a,
		"wheel_id": wheel_id,
		"wheel_diameter_m": wheel_diameter_mm * 0.001,
		"wheel_radius_m": wheel_radius_m,
		"wheel_width_m": wheel_width_mm * 0.001,
		"track_m": track_m,
		"surface_mu": surface_mu,
		"driven_weight_fraction": driven_weight_fraction,
		"mechanism_id": mechanism_id,
		"has_pickup": has_pickup,
		"gate_travel_m": gate_travel_mm * 0.001,
		"lift_max_force_n": lift_max_force_n,
		"intake_width_m": intake_width_mm * 0.001,
		"sensor_suite_id": sensor_suite_id,
		"tof_ray_count": tof_ray_count,
		"has_camera": has_camera,
		"sizing_box_pass": bool(gates["sizing_box_pass"]),
		"r01_max_start_cube_12in_pass": bool(gates["r01_max_start_cube_12in_pass"]),
		"r01_min_base_10x10x3_status": str(gates["r01_min_base_10x10x3_status"]),
		"motor_hub_conflict": bool(gates["motor_hub_conflict"]),
		"motor_gap_mm": float(gates["motor_gap_mm"]),
		"motor_gap_pass": bool(gates["motor_gap_pass"]),
		"max_wheel_speed_m_s": float(gates["max_wheel_speed_m_s"]),
		"max_accel_m_s2": float(gates["max_accel_m_s2"]),
		"uturn_speed_limit_m_s": float(gates["uturn_speed_limit_m_s"]),
		"pit_fixture_enabled": pit_fixture_on,
		"tire_mass_g": tire_mass_g,
		"tire_mass_kg": tire_mass_g * 0.001,
		"tire_ground_mu": tire_ground_mu,
	}


func _snapshot_state_dict() -> Dictionary:
	return {
		"chassis_id": chassis_id,
		"chassis_shape": chassis_shape,
		"chassis_width_in": chassis_width_in,
		"chassis_length_in": chassis_length_in,
		"deck_height_mm": deck_height_mm,
		"chassis_mass_kg": chassis_mass_kg,
		"electronics_mass_kg": electronics_mass_kg,
		"motor_id": motor_id,
		"motor_voltage_v": motor_voltage_v,
		"source_voltage_v": source_voltage_v,
		"source_resistance_ohm": source_resistance_ohm,
		"driver_current_limit_a": driver_current_limit_a,
		"motor_no_load_rpm": motor_no_load_rpm,
		"motor_stall_kg_cm": motor_stall_kg_cm,
		"motor_stall_a": motor_stall_a,
		"motor_no_load_a": motor_no_load_a,
		"motor_mass_g": motor_mass_g,
		"motor_gear_ratio": motor_gear_ratio,
		"motor_d_mm": motor_d_mm,
		"motor_l_mm": motor_l_mm,
		"motor_shaft_d_mm": motor_shaft_d_mm,
		"motor_shaft_l_mm": motor_shaft_l_mm,
		"motor_output_cpr": motor_output_cpr,
		"wheel_id": wheel_id,
		"wheel_diameter_mm": wheel_diameter_mm,
		"wheel_width_mm": wheel_width_mm,
		"wheel_mass_g": wheel_mass_g,
		"track_mm": track_mm,
		"hub_offset_mm": hub_offset_mm,
		"surface_mu": surface_mu,
		"driven_weight_fraction": driven_weight_fraction,
		"rolling_resistance_coeff": rolling_resistance_coeff,
		"mechanism_id": mechanism_id,
		"mechanism_mass_kg": mechanism_mass_kg,
		"mechanism_length_extra_in": mechanism_length_extra_in,
		"mechanism_height_in": mechanism_height_in,
		"has_pickup": has_pickup,
		"gate_travel_mm": gate_travel_mm,
		"lift_max_force_n": lift_max_force_n,
		"intake_width_mm": intake_width_mm,
		"mechanism_com_x_m": mechanism_com_x_m,
		"mechanism_com_y_m": mechanism_com_y_m,
		"sensor_suite_id": sensor_suite_id,
		"sensor_mass_kg": sensor_mass_kg,
		"tof_ray_count": tof_ray_count,
		"has_camera": has_camera,
		"has_reflectance": has_reflectance,
		"has_pocket_sensor": has_pocket_sensor,
		"sensor_height_in": sensor_height_in,
		"uturn_radius_in": uturn_radius_in,
		"k_rpm_per_duty_l": k_rpm_per_duty_l,
		"k_rpm_per_duty_r": k_rpm_per_duty_r,
		"deadband_duty_l": deadband_duty_l,
		"deadband_duty_r": deadband_duty_r,
		"tau_s_l": tau_s_l,
		"tau_s_r": tau_s_r,
	}


func _load_state_dict(state: Dictionary) -> void:
	chassis_id = str(state["chassis_id"])
	chassis_shape = str(state["chassis_shape"])
	chassis_width_in = float(state["chassis_width_in"])
	chassis_length_in = float(state["chassis_length_in"])
	deck_height_mm = float(state["deck_height_mm"])
	chassis_mass_kg = float(state["chassis_mass_kg"])
	electronics_mass_kg = float(state["electronics_mass_kg"])
	motor_id = str(state["motor_id"])
	motor_voltage_v = float(state["motor_voltage_v"])
	source_voltage_v = float(state["source_voltage_v"])
	source_resistance_ohm = float(state["source_resistance_ohm"])
	driver_current_limit_a = float(state["driver_current_limit_a"])
	motor_no_load_rpm = float(state["motor_no_load_rpm"])
	motor_stall_kg_cm = float(state["motor_stall_kg_cm"])
	motor_stall_a = float(state["motor_stall_a"])
	motor_no_load_a = float(state["motor_no_load_a"])
	motor_mass_g = float(state["motor_mass_g"])
	motor_gear_ratio = float(state["motor_gear_ratio"])
	motor_d_mm = float(state["motor_d_mm"])
	motor_l_mm = float(state["motor_l_mm"])
	motor_shaft_d_mm = float(state["motor_shaft_d_mm"])
	motor_shaft_l_mm = float(state["motor_shaft_l_mm"])
	motor_output_cpr = int(state["motor_output_cpr"])
	wheel_id = str(state["wheel_id"])
	wheel_diameter_mm = float(state["wheel_diameter_mm"])
	wheel_width_mm = float(state["wheel_width_mm"])
	wheel_mass_g = float(state["wheel_mass_g"])
	track_mm = float(state["track_mm"])
	hub_offset_mm = float(state["hub_offset_mm"])
	surface_mu = float(state["surface_mu"])
	driven_weight_fraction = float(state["driven_weight_fraction"])
	rolling_resistance_coeff = float(state["rolling_resistance_coeff"])
	mechanism_id = str(state["mechanism_id"])
	mechanism_mass_kg = float(state["mechanism_mass_kg"])
	mechanism_length_extra_in = float(state["mechanism_length_extra_in"])
	mechanism_height_in = float(state["mechanism_height_in"])
	has_pickup = bool(state["has_pickup"])
	gate_travel_mm = float(state["gate_travel_mm"])
	lift_max_force_n = float(state["lift_max_force_n"])
	intake_width_mm = float(state["intake_width_mm"])
	mechanism_com_x_m = float(state["mechanism_com_x_m"])
	mechanism_com_y_m = float(state["mechanism_com_y_m"])
	sensor_suite_id = str(state["sensor_suite_id"])
	sensor_mass_kg = float(state["sensor_mass_kg"])
	tof_ray_count = int(state["tof_ray_count"])
	has_camera = bool(state["has_camera"])
	has_reflectance = bool(state["has_reflectance"])
	has_pocket_sensor = bool(state.get("has_pocket_sensor", false))
	sensor_height_in = float(state["sensor_height_in"])
	uturn_radius_in = float(state["uturn_radius_in"])
	k_rpm_per_duty_l = float(state.get("k_rpm_per_duty_l", 0.0))
	k_rpm_per_duty_r = float(state.get("k_rpm_per_duty_r", 0.0))
	deadband_duty_l = float(state.get("deadband_duty_l", 0.0))
	deadband_duty_r = float(state.get("deadband_duty_r", 0.0))
	tau_s_l = float(state.get("tau_s_l", 0.0))
	tau_s_r = float(state.get("tau_s_r", 0.0))


func _apply_patch_to_state(state: Dictionary, patch: Dictionary) -> String:
	for k in patch.keys():
		var key_str := str(k)
		if not state.has(key_str):
			return "Unknown config field '%s'" % key_str

	# Apply presets first, then apply explicit field overrides on top.
	for preset_key in ["chassis_id", "motor_id", "wheel_id", "mechanism_id", "sensor_suite_id"]:
		if patch.has(preset_key):
			if not (patch[preset_key] is String):
				return "Field '%s' must be a String" % preset_key
			var preset_id: String = patch[preset_key]
			var presets: Dictionary = PRESET_MAP[preset_key]
			if not presets.has(preset_id):
				return "Unknown %s '%s'" % [preset_key, preset_id]
			state[preset_key] = preset_id
			var defaults: Dictionary = presets[preset_id]
			for dk in defaults.keys():
				state[dk] = defaults[dk]

	for k in patch.keys():
		var key_str := str(k)
		if PRESET_MAP.has(key_str):
			continue
		var val: Variant = patch[k]
		if key_str in STRING_FIELDS:
			if not (val is String):
				return "Field '%s' must be a String" % key_str
			state[key_str] = str(val)
		elif key_str in BOOL_FIELDS:
			if typeof(val) != TYPE_BOOL:
				return "Field '%s' must be a bool" % key_str
			state[key_str] = bool(val)
		elif key_str in INT_FIELDS:
			if not _is_valid_int_value(val):
				return "Field '%s' must be an integer" % key_str
			state[key_str] = int(roundf(float(val)))
		elif key_str in FLOAT_FIELDS:
			if not _is_finite_number(val):
				return "Field '%s' must be a finite number" % key_str
			state[key_str] = float(val)
		else:
			return "Unsupported field '%s'" % key_str

	return ""


static func _is_finite_number(val: Variant) -> bool:
	var t := typeof(val)
	if t != TYPE_FLOAT and t != TYPE_INT:
		return false
	return is_finite(float(val))


static func _is_valid_int_value(val: Variant) -> bool:
	var t := typeof(val)
	if t == TYPE_INT:
		return true
	if t == TYPE_FLOAT:
		var fv := float(val)
		return is_finite(fv) and absf(fv - roundf(fv)) < 1e-6
	return false


static func _validate_state_dict(s: Dictionary) -> String:
	for fk in FLOAT_FIELDS:
		if not _is_finite_number(s.get(fk, null)):
			return "Non-finite field '%s'" % fk

	for preset_key in ["chassis_id", "motor_id", "wheel_id", "mechanism_id", "sensor_suite_id"]:
		var presets: Dictionary = PRESET_MAP[preset_key]
		if not presets.has(str(s[preset_key])):
			return "Unknown %s '%s'" % [preset_key, str(s[preset_key])]

	if not (str(s["chassis_shape"]) in ["square", "round"]):
		return "Invalid chassis_shape '%s'" % str(s["chassis_shape"])

	for rule in FLOAT_VALIDATION_RULES:
		var field: String = rule[0]
		var kind: String = rule[1]
		var lo: float = float(rule[2])
		var hi: float = float(rule[3])
		var val := float(s[field])
		var err := ""
		if kind == "pos":
			err = _check_positive(val, hi, field)
		elif kind == "nonneg":
			err = _check_non_negative(val, hi, field)
		else:
			err = _check_range(val, lo, hi, field)
		if not err.is_empty():
			return err

	var err := _check_non_negative(float(s["motor_no_load_a"]), float(s["motor_stall_a"]) - 1e-4, "motor_no_load_a")
	if not err.is_empty():
		return err

	if int(s["motor_output_cpr"]) <= 0:
		return "Field 'motor_output_cpr' must be > 0"
	if int(s["tof_ray_count"]) < 0 or int(s["tof_ray_count"]) > 64:
		return "Field 'tof_ray_count' must be in 0..64"

	return ""


static func _check_positive(val: float, max_val: float, label: String) -> String:
	if not is_finite(val) or val <= 0.0 or val > max_val:
		return "Field '%s' must be in (0, %s] (got %s)" % [label, str(max_val), str(val)]
	return ""


static func _check_non_negative(val: float, max_val: float, label: String) -> String:
	if not is_finite(val) or val < 0.0 or val > max_val:
		return "Field '%s' must be in [0, %s] (got %s)" % [label, str(max_val), str(val)]
	return ""


static func _check_range(val: float, min_val: float, max_val: float, label: String) -> String:
	if not is_finite(val) or val < min_val or val > max_val:
		return "Field '%s' must be in [%s, %s] (got %s)" % [label, str(min_val), str(max_val), str(val)]
	return ""
