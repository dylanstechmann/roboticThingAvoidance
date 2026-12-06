class_name RobotDynamics
extends RefCounted

const BUS_ITERATIONS := 6
const FRICTION_SMOOTHING_RAD_S := 0.5


static func wheel_commands_to_forces(
	cfg: RobotConfig,
	v_cmd_norm: float,
	w_cmd_norm: float,
	current_v_m_s: float,
	current_w_rad_s: float,
	surface_mu: float,
	noise_params: Dictionary = {}
) -> Dictionary:
	if cfg == null or not _all_finite([v_cmd_norm, w_cmd_norm, current_v_m_s, current_w_rad_s, surface_mu]):
		return _zero_result()

	var wheel_radius_m := (cfg.wheel_diameter_mm * 0.5) * 0.001
	var track_m := cfg.track_mm * 0.001
	var half_track_m := track_m * 0.5
	var mass_kg := cfg.get_total_mass_kg()
	if wheel_radius_m <= 0.0 or half_track_m <= 0.0 or mass_kg <= 0.0:
		return _zero_result()

	var rated_v := maxf(1e-6, cfg.motor_voltage_v)
	var v_drop := float(noise_params.get("voltage_drop_v", 0.0)) if (not noise_params.is_empty() and not bool(noise_params.get("is_nominal", true))) else 0.0
	var extra_r := float(noise_params.get("extra_r_ohm", 0.0)) if (not noise_params.is_empty() and not bool(noise_params.get("is_nominal", true))) else 0.0
	var source_v := maxf(0.0, cfg.source_voltage_v - maxf(0.0, v_drop))
	var r_source := maxf(0.0, cfg.source_resistance_ohm + maxf(0.0, extra_r))
	var limit_a := maxf(1e-6, cfg.driver_current_limit_a)
	var no_load_omega := maxf(1e-6, cfg.motor_no_load_rpm * TAU / 60.0)
	var stall_a := maxf(1e-6, cfg.motor_stall_a)
	var no_load_a := clampf(cfg.motor_no_load_a, 0.0, stall_a - 1e-6)
	var stall_torque_nm := maxf(0.0, cfg.motor_stall_kg_cm * 0.0980665)

	var ideal_omega := no_load_omega / maxf(1e-6, 1.0 - no_load_a / stall_a)
	var kt := stall_torque_nm / maxf(1e-6, stall_a - no_load_a)

	var omega_l := (current_v_m_s - half_track_m * current_w_rad_s) / wheel_radius_m
	var omega_r := (current_v_m_s + half_track_m * current_w_rad_s) / wheel_radius_m

	var v_norm := clampf(v_cmd_norm, -1.0, 1.0)
	var w_norm := clampf(w_cmd_norm, -1.0, 1.0)
	var raw_duty_l := v_norm - w_norm
	var raw_duty_r := v_norm + w_norm
	var duty_l := clampf(raw_duty_l, -1.0, 1.0)
	var duty_r := clampf(raw_duty_r, -1.0, 1.0)
	var cmd_saturated := (absf(raw_duty_l) > 1.0 + 1e-9) or (absf(raw_duty_r) > 1.0 + 1e-9)

	var bus_v := source_v
	var i_l := 0.0
	var i_r := 0.0
	var supply_a := 0.0
	for _iter in range(BUS_ITERATIONS):
		i_l = clampf(stall_a * (duty_l * bus_v / rated_v - omega_l / ideal_omega), -limit_a, limit_a)
		i_r = clampf(stall_a * (duty_r * bus_v / rated_v - omega_r / ideal_omega), -limit_a, limit_a)
		supply_a = maxf(0.0, duty_l * i_l) + maxf(0.0, duty_r * i_r)
		bus_v = maxf(0.0, source_v - r_source * supply_a)

	i_l = clampf(stall_a * (duty_l * bus_v / rated_v - omega_l / ideal_omega), -limit_a, limit_a)
	i_r = clampf(stall_a * (duty_r * bus_v / rated_v - omega_r / ideal_omega), -limit_a, limit_a)
	supply_a = maxf(0.0, duty_l * i_l) + maxf(0.0, duty_r * i_r)

	var torque_l := _motor_output_torque(i_l, omega_l, kt, no_load_a)
	var torque_r := _motor_output_torque(i_r, omega_r, kt, no_load_a)

	var raw_force_l := torque_l / wheel_radius_m
	var raw_force_r := torque_r / wheel_radius_m

	var mu := maxf(0.0, surface_mu)
	var normal_per_wheel := 0.5 * cfg.driven_weight_fraction * mass_kg * RobotConfig.G_MPS2
	var traction_cap_n := mu * normal_per_wheel

	var left_force_n := clampf(raw_force_l, -traction_cap_n, traction_cap_n)
	var right_force_n := clampf(raw_force_r, -traction_cap_n, traction_cap_n)

	var demanded_total := absf(raw_force_l) + absf(raw_force_r)
	var excess_total := absf(raw_force_l - left_force_n) + absf(raw_force_r - right_force_n)
	var slip_ratio := excess_total / demanded_total if demanded_total > 1e-9 else 0.0

	var current_saturated := (absf(i_l) >= limit_a - 1e-6) or (absf(i_r) >= limit_a - 1e-6)
	var traction_saturated := (absf(raw_force_l) > traction_cap_n + 1e-6) or (absf(raw_force_r) > traction_cap_n + 1e-6)
	var saturated := cmd_saturated or current_saturated or traction_saturated

	var forward_force_n := left_force_n + right_force_n
	var yaw_torque_nm := half_track_m * (right_force_n - left_force_n)

	return {
		"left_force_n": left_force_n,
		"right_force_n": right_force_n,
		"bus_v": bus_v,
		"current_a": supply_a,
		"saturated": saturated,
		"slip_ratio": slip_ratio,
		"forward_force_n": forward_force_n,
		"yaw_torque_nm": yaw_torque_nm,
		"left_current_a": i_l,
		"right_current_a": i_r,
		"left_torque_nm": torque_l,
		"right_torque_nm": torque_r,
		"traction_cap_n": traction_cap_n,
	}


static func _motor_output_torque(current_a: float, omega_rad_s: float, kt: float, no_load_a: float) -> float:
	var tau_em := kt * current_a
	var tau_nl := kt * no_load_a
	var speed_blend := tanh(omega_rad_s / FRICTION_SMOOTHING_RAD_S)
	var tau_after_kinetic := tau_em - tau_nl * speed_blend
	var static_cap := tau_nl * (1.0 - absf(speed_blend))
	if absf(tau_after_kinetic) <= static_cap:
		return 0.0
	return tau_after_kinetic - signf(tau_after_kinetic) * static_cap


static func _all_finite(values: Array[float]) -> bool:
	for v in values:
		if is_nan(v) or is_inf(v):
			return false
	return true


static func _zero_result() -> Dictionary:
	return {
		"left_force_n": 0.0,
		"right_force_n": 0.0,
		"bus_v": 0.0,
		"current_a": 0.0,
		"saturated": false,
		"slip_ratio": 0.0,
		"forward_force_n": 0.0,
		"yaw_torque_nm": 0.0,
		"left_current_a": 0.0,
		"right_current_a": 0.0,
		"left_torque_nm": 0.0,
		"right_torque_nm": 0.0,
		"traction_cap_n": 0.0,
	}
