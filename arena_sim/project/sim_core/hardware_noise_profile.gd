class_name HardwareNoiseProfile
extends RefCounted

## Deterministic seeded sim-to-real hardware perturbation profiles for arena_sim.
## Default profile ("nominal") applies zero perturbations so baseline 120 Hz Jolt
## benchmarks and unit tests remain bit-identical.

const PROFILE_ORDER: Array[String] = [
	"nominal",
	"bench_conservative",
	"harsh_floor",
]

const DEFAULT_TOF_GRAZING_ANGLE_DEG := 68.0
const DEFAULT_REFLECTANCE_EDGE_JITTER_IN := 0.25
const DEFAULT_I2C_TOF_HZ := 25.0
const DEFAULT_I2C_TOF_FOV_DEG := 20.0
const DEFAULT_I2C_TOF_SUBRAYS := 3

const PROFILES: Dictionary = {
	"nominal": {
		"label": "Clean Nominal (Default)",
		"description": "Ideal zero-bias baseline (exact parity with synthetic benchmark suite).",
		"voltage_drop_v": 0.0,
		"extra_r_ohm": 0.0,
		"surface_mu_scale_min": 1.0,
		"surface_mu_scale_max": 1.0,
		"encoder_scale_jitter": 0.0,
		"gyro_bias_max_rad_s": 0.0,
		"gyro_noise_rad_s": 0.0,
		"tof_noise_in": 0.0,
		"tof_dropout": 0.0,
		"tof_dropout_prob": 0.0,
		"tof_grazing_angle_deg": DEFAULT_TOF_GRAZING_ANGLE_DEG,
		"tof_grazing_dropout_prob": 0.0,
		"reflectance_scuff_dropout": false,
		"reflectance_edge_jitter_in": 0.0,
		"reflectance_scuff_prob": 0.0,
		"realistic_i2c_tof": false,
		"tof_i2c_hz": DEFAULT_I2C_TOF_HZ,
		"tof_fov_cone_deg": DEFAULT_I2C_TOF_FOV_DEG,
		"tof_subray_count": DEFAULT_I2C_TOF_SUBRAYS,
		"motor_lr_asymmetry": 0.0,
		"k_rpm_per_duty_l": 0.0,
		"k_rpm_per_duty_r": 0.0,
		"deadband_duty_l": 0.0,
		"deadband_duty_r": 0.0,
		"tau_s_l": 0.0,
		"tau_s_r": 0.0,
		"plush_mass_scale_min": 1.0,
		"plush_mass_scale_max": 1.0,
		"plush_friction_scale_min": 1.0,
		"plush_friction_scale_max": 1.0,
	},
	"bench_conservative": {
		"label": "Bench Conservative (Sag + Slip + ToF)",
		"description": "Pre-floor E02/E03 bench tolerance envelope: 1.2 V pack sag, +/-2.5% enc bias, IMU drift, ToF noise & 8% dropout.",
		"voltage_drop_v": 1.2,
		"extra_r_ohm": 0.08,
		"surface_mu_scale_min": 0.85,
		"surface_mu_scale_max": 1.05,
		"encoder_scale_jitter": 0.025,
		"gyro_bias_max_rad_s": 0.020,
		"gyro_noise_rad_s": 0.015,
		"tof_noise_in": 0.45,
		"tof_dropout": 0.08,
		"tof_dropout_prob": 0.08,
		"tof_grazing_angle_deg": DEFAULT_TOF_GRAZING_ANGLE_DEG,
		"tof_grazing_dropout_prob": 0.35,
		"reflectance_scuff_dropout": false,
		"reflectance_edge_jitter_in": DEFAULT_REFLECTANCE_EDGE_JITTER_IN,
		"reflectance_scuff_prob": 0.06,
		"realistic_i2c_tof": false,
		"tof_i2c_hz": DEFAULT_I2C_TOF_HZ,
		"tof_fov_cone_deg": DEFAULT_I2C_TOF_FOV_DEG,
		"tof_subray_count": DEFAULT_I2C_TOF_SUBRAYS,
		"motor_lr_asymmetry": 0.025,
		"k_rpm_per_duty_l": 0.0,
		"k_rpm_per_duty_r": 0.0,
		"deadband_duty_l": 0.020,
		"deadband_duty_r": 0.022,
		"tau_s_l": 0.035,
		"tau_s_r": 0.040,
		"plush_mass_scale_min": 0.85,
		"plush_mass_scale_max": 1.20,
		"plush_friction_scale_min": 0.80,
		"plush_friction_scale_max": 1.20,
	},
	"harsh_floor": {
		"label": "Harsh Venue Floor (Stress)",
		"description": "Worst-case venue stress: 1.8 V sag, dusty slick plywood (0.68-0.92x mu), +/-5% wheel slip, 15% ToF dropout.",
		"voltage_drop_v": 1.8,
		"extra_r_ohm": 0.16,
		"surface_mu_scale_min": 0.68,
		"surface_mu_scale_max": 0.92,
		"encoder_scale_jitter": 0.050,
		"gyro_bias_max_rad_s": 0.045,
		"gyro_noise_rad_s": 0.035,
		"tof_noise_in": 0.85,
		"tof_dropout": 0.15,
		"tof_dropout_prob": 0.15,
		"tof_grazing_angle_deg": DEFAULT_TOF_GRAZING_ANGLE_DEG,
		"tof_grazing_dropout_prob": 0.60,
		"reflectance_scuff_dropout": false,
		"reflectance_edge_jitter_in": DEFAULT_REFLECTANCE_EDGE_JITTER_IN,
		"reflectance_scuff_prob": 0.12,
		"realistic_i2c_tof": false,
		"tof_i2c_hz": DEFAULT_I2C_TOF_HZ,
		"tof_fov_cone_deg": DEFAULT_I2C_TOF_FOV_DEG,
		"tof_subray_count": DEFAULT_I2C_TOF_SUBRAYS,
		"motor_lr_asymmetry": 0.050,
		"k_rpm_per_duty_l": 0.0,
		"k_rpm_per_duty_r": 0.0,
		"deadband_duty_l": 0.040,
		"deadband_duty_r": 0.045,
		"tau_s_l": 0.060,
		"tau_s_r": 0.070,
		"plush_mass_scale_min": 0.75,
		"plush_mass_scale_max": 1.40,
		"plush_friction_scale_min": 0.70,
		"plush_friction_scale_max": 1.35,
	},
}


static func normalize_profile_id(profile_id: String) -> String:
	var clean := profile_id.strip_edges().to_lower()
	return clean if PROFILES.has(clean) else "nominal"


static func is_valid_profile(profile_id: String) -> bool:
	return PROFILES.has(profile_id.strip_edges().to_lower())


static func get_profile_label(profile_id: String) -> String:
	var key := normalize_profile_id(profile_id)
	return str((PROFILES[key] as Dictionary).get("label", key))


static func sample_realization(profile_id: String, seed_val: int, overrides: Dictionary = {}) -> Dictionary:
	var key := normalize_profile_id(profile_id)
	var spec: Dictionary = PROFILES[key] as Dictionary
	var out: Dictionary = {}
	if key == "nominal":
		out = {
			"profile_id": "nominal",
			"label": str(spec["label"]),
			"is_nominal": true,
			"seed": seed_val,
			"voltage_drop_v": 0.0,
			"extra_r_ohm": 0.0,
			"surface_mu_scale": 1.0,
			"enc_scale_left": 1.0,
			"enc_scale_right": 1.0,
			"gyro_bias_rad_s": 0.0,
			"gyro_noise_rad_s": 0.0,
			"tof_noise_in": 0.0,
			"tof_dropout": 0.0,
			"tof_dropout_prob": 0.0,
			"tof_grazing_angle_deg": float(spec.get("tof_grazing_angle_deg", DEFAULT_TOF_GRAZING_ANGLE_DEG)),
			"tof_grazing_dropout_prob": 0.0,
			"reflectance_scuff_dropout": false,
			"reflectance_edge_jitter_in": 0.0,
			"reflectance_scuff_prob": 0.0,
			"realistic_i2c_tof": false,
			"tof_i2c_hz": float(spec.get("tof_i2c_hz", DEFAULT_I2C_TOF_HZ)),
			"tof_fov_cone_deg": float(spec.get("tof_fov_cone_deg", DEFAULT_I2C_TOF_FOV_DEG)),
			"tof_subray_count": int(spec.get("tof_subray_count", DEFAULT_I2C_TOF_SUBRAYS)),
			"motor_scale_l": 1.0,
			"motor_scale_r": 1.0,
			"k_rpm_per_duty_l": 0.0,
			"k_rpm_per_duty_r": 0.0,
			"deadband_duty_l": 0.0,
			"deadband_duty_r": 0.0,
			"tau_s_l": 0.0,
			"tau_s_r": 0.0,
			"plush_mass_scale": 1.0,
			"plush_friction_scale": 1.0,
		}
	else:
		var salt := 101 if key == "bench_conservative" else 211
		var rng := RandomNumberGenerator.new()
		rng.seed = int((absi(seed_val) * 1664525 + salt * 1013904223) & 0x7fffffff)

		var enc_j := float(spec["encoder_scale_jitter"])
		var g_bias_max := float(spec["gyro_bias_max_rad_s"])
		var surf_mu_s := snappedf(rng.randf_range(float(spec["surface_mu_scale_min"]), float(spec["surface_mu_scale_max"])), 0.001)
		var enc_l := snappedf(1.0 + rng.randf_range(-enc_j, enc_j), 0.0005)
		var enc_r := snappedf(1.0 + rng.randf_range(-enc_j, enc_j), 0.0005)
		var g_bias := snappedf(rng.randf_range(-g_bias_max, g_bias_max), 0.0001)
		var p_mass_s := snappedf(rng.randf_range(float(spec["plush_mass_scale_min"]), float(spec["plush_mass_scale_max"])), 0.001)
		var p_fric_s := snappedf(rng.randf_range(float(spec["plush_friction_scale_min"]), float(spec["plush_friction_scale_max"])), 0.001)

		var lr_asym := float(spec.get("motor_lr_asymmetry", 0.0))
		var asym_delta := snappedf(rng.randf_range(-lr_asym, lr_asym), 0.0005) if lr_asym > 0.0 else 0.0
		var tof_drop := snappedf(float(spec["tof_dropout"]), 0.001)

		out = {
			"profile_id": key,
			"label": str(spec["label"]),
			"is_nominal": false,
			"seed": seed_val,
			"voltage_drop_v": snappedf(float(spec["voltage_drop_v"]), 0.01),
			"extra_r_ohm": snappedf(float(spec["extra_r_ohm"]), 0.001),
			"surface_mu_scale": surf_mu_s,
			"enc_scale_left": enc_l,
			"enc_scale_right": enc_r,
			"gyro_bias_rad_s": g_bias,
			"gyro_noise_rad_s": snappedf(float(spec["gyro_noise_rad_s"]), 0.0001),
			"tof_noise_in": snappedf(float(spec["tof_noise_in"]), 0.01),
			"tof_dropout": tof_drop,
			"tof_dropout_prob": tof_drop,
			"tof_grazing_angle_deg": float(spec.get("tof_grazing_angle_deg", DEFAULT_TOF_GRAZING_ANGLE_DEG)),
			"tof_grazing_dropout_prob": snappedf(float(spec.get("tof_grazing_dropout_prob", 0.0)), 0.001),
			"reflectance_scuff_dropout": bool(spec.get("reflectance_scuff_dropout", false)),
			"reflectance_edge_jitter_in": snappedf(float(spec.get("reflectance_edge_jitter_in", DEFAULT_REFLECTANCE_EDGE_JITTER_IN)), 0.01),
			"reflectance_scuff_prob": snappedf(float(spec.get("reflectance_scuff_prob", 0.0)), 0.001),
			"realistic_i2c_tof": bool(spec.get("realistic_i2c_tof", false)),
			"tof_i2c_hz": float(spec.get("tof_i2c_hz", DEFAULT_I2C_TOF_HZ)),
			"tof_fov_cone_deg": float(spec.get("tof_fov_cone_deg", DEFAULT_I2C_TOF_FOV_DEG)),
			"tof_subray_count": int(spec.get("tof_subray_count", DEFAULT_I2C_TOF_SUBRAYS)),
			"motor_scale_l": snappedf(1.0 + asym_delta, 0.0005),
			"motor_scale_r": snappedf(1.0 - asym_delta, 0.0005),
			"k_rpm_per_duty_l": float(spec.get("k_rpm_per_duty_l", 0.0)),
			"k_rpm_per_duty_r": float(spec.get("k_rpm_per_duty_r", 0.0)),
			"deadband_duty_l": float(spec.get("deadband_duty_l", 0.0)),
			"deadband_duty_r": float(spec.get("deadband_duty_r", 0.0)),
			"tau_s_l": float(spec.get("tau_s_l", 0.0)),
			"tau_s_r": float(spec.get("tau_s_r", 0.0)),
			"plush_mass_scale": p_mass_s,
			"plush_friction_scale": p_fric_s,
		}

	if overrides is Dictionary and not overrides.is_empty():
		for ok_key in overrides.keys():
			out[str(ok_key)] = overrides[ok_key]
		if bool(out.get("reflectance_scuff_dropout", false)):
			if float(out.get("reflectance_edge_jitter_in", 0.0)) <= 0.0:
				out["reflectance_edge_jitter_in"] = DEFAULT_REFLECTANCE_EDGE_JITTER_IN
			if float(out.get("reflectance_scuff_prob", 0.0)) <= 0.0:
				out["reflectance_scuff_prob"] = 0.06
		if out.has("tof_dropout_prob") and not out.has("tof_dropout"):
			out["tof_dropout"] = float(out["tof_dropout_prob"])
		elif out.has("tof_dropout"):
			out["tof_dropout_prob"] = float(out["tof_dropout"])
	return out


static func oblique_tof_dropout_prob(incidence_deg: float, realization: Dictionary) -> float:
	if realization.is_empty():
		return 0.0
	var base_p := clampf(float(realization.get("tof_dropout", realization.get("tof_dropout_prob", 0.0))), 0.0, 1.0)
	var is_nom := bool(realization.get("is_nominal", true))
	var grazing_max := clampf(float(realization.get("tof_grazing_dropout_prob", 0.0)), 0.0, 1.0)
	if is_nom and grazing_max <= 0.0:
		return base_p
	var grazing_deg := float(realization.get("tof_grazing_angle_deg", DEFAULT_TOF_GRAZING_ANGLE_DEG))
	var abs_inc := absf(incidence_deg) if is_finite(incidence_deg) else 0.0
	if abs_inc <= grazing_deg or grazing_max <= 0.0:
		return base_p
	var frac := clampf((abs_inc - grazing_deg) / maxf(1.0, 90.0 - grazing_deg), 0.0, 1.0)
	var extra := grazing_max * pow(frac, 0.75)
	return clampf(1.0 - (1.0 - base_p) * (1.0 - extra), 0.0, 1.0)


static func get_reflectance_options(realization: Dictionary) -> Dictionary:
	var enabled := bool(realization.get("reflectance_scuff_dropout", false))
	return {
		"enabled": enabled,
		"edge_jitter_in": float(realization.get("reflectance_edge_jitter_in", DEFAULT_REFLECTANCE_EDGE_JITTER_IN)) if enabled else 0.0,
		"scuff_prob": float(realization.get("reflectance_scuff_prob", 0.06)) if enabled else 0.0,
	}


static func get_i2c_tof_options(realization: Dictionary) -> Dictionary:
	var enabled := bool(realization.get("realistic_i2c_tof", false))
	var hz := maxf(1.0, float(realization.get("tof_i2c_hz", DEFAULT_I2C_TOF_HZ)))
	return {
		"enabled": enabled,
		"hz": hz,
		"period_s": 1.0 / hz,
		"fov_cone_deg": float(realization.get("tof_fov_cone_deg", DEFAULT_I2C_TOF_FOV_DEG)),
		"subray_count": maxi(1, int(realization.get("tof_subray_count", DEFAULT_I2C_TOF_SUBRAYS))),
	}


static func perturb_reflectance_bits(
	bits: Array[bool],
	realization: Dictionary,
	rng: RandomNumberGenerator
) -> Array[bool]:
	var out: Array[bool] = bits.duplicate()
	if not bool(realization.get("reflectance_scuff_dropout", false)) or rng == null:
		return out
	var scuff_p := clampf(float(realization.get("reflectance_scuff_prob", 0.0)), 0.0, 1.0)
	if scuff_p <= 0.0:
		return out
	for i in range(out.size()):
		if out[i] and rng.randf() < scuff_p:
			out[i] = false
	return out
