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


static func sample_realization(profile_id: String, seed_val: int) -> Dictionary:
	var key := normalize_profile_id(profile_id)
	var spec: Dictionary = PROFILES[key] as Dictionary
	if key == "nominal":
		return {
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
			"plush_mass_scale": 1.0,
			"plush_friction_scale": 1.0,
		}

	var salt := 101 if key == "bench_conservative" else 211
	var rng := RandomNumberGenerator.new()
	rng.seed = int((absi(seed_val) * 1664525 + salt * 1013904223) & 0x7fffffff)

	var enc_j := float(spec["encoder_scale_jitter"])
	var g_bias_max := float(spec["gyro_bias_max_rad_s"])
	return {
		"profile_id": key,
		"label": str(spec["label"]),
		"is_nominal": false,
		"seed": seed_val,
		"voltage_drop_v": snappedf(float(spec["voltage_drop_v"]), 0.01),
		"extra_r_ohm": snappedf(float(spec["extra_r_ohm"]), 0.001),
		"surface_mu_scale": snappedf(rng.randf_range(float(spec["surface_mu_scale_min"]), float(spec["surface_mu_scale_max"])), 0.001),
		"enc_scale_left": snappedf(1.0 + rng.randf_range(-enc_j, enc_j), 0.0005),
		"enc_scale_right": snappedf(1.0 + rng.randf_range(-enc_j, enc_j), 0.0005),
		"gyro_bias_rad_s": snappedf(rng.randf_range(-g_bias_max, g_bias_max), 0.0001),
		"gyro_noise_rad_s": snappedf(float(spec["gyro_noise_rad_s"]), 0.0001),
		"tof_noise_in": snappedf(float(spec["tof_noise_in"]), 0.01),
		"tof_dropout": snappedf(float(spec["tof_dropout"]), 0.001),
		"plush_mass_scale": snappedf(rng.randf_range(float(spec["plush_mass_scale_min"]), float(spec["plush_mass_scale_max"])), 0.001),
		"plush_friction_scale": snappedf(rng.randf_range(float(spec["plush_friction_scale_min"]), float(spec["plush_friction_scale_max"])), 0.001),
	}
