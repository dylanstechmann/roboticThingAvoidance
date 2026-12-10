class_name RobotDynamics
extends RefCounted

const BUS_ITERATIONS := 6
const FRICTION_SMOOTHING_RAD_S := 0.5
const WHEELSPIN_ENCODER_GAIN := 0.35
const DEFAULT_THERMAL_R_CW := 4.5
const DEFAULT_THERMAL_C_JC := 45.0


static func _resolve_motor_param(
	key: String,
	default_val: float,
	cfg: RobotConfig,
	noise_params: Dictionary,
	dyn_state: Dictionary,
	allow_noise_when_nominal: bool = true
) -> float:
	var zero_is_unset := is_equal_approx(default_val, 0.0)
	if dyn_state.has(key) and is_finite(float(dyn_state[key])):
		var dv := float(dyn_state[key])
		if not zero_is_unset or absf(dv) > 1e-9:
			return dv
	if not noise_params.is_empty():
		var is_nom := bool(noise_params.get("is_nominal", true))
		if (allow_noise_when_nominal or not is_nom) and noise_params.has(key) and is_finite(float(noise_params[key])):
			var nv := float(noise_params[key])
			if not zero_is_unset or absf(nv) > 1e-9:
				return nv
	if cfg != null:
		var cfg_val: Variant = cfg.get(key)
		if (cfg_val is float or cfg_val is int) and is_finite(float(cfg_val)):
			var cv := float(cfg_val)
			if not zero_is_unset or absf(cv) > 1e-9:
				return cv
	return default_val


static func compute_slipped_encoder_omega(omega_ground: float, u_cmd: float, slip_ratio: float) -> float:
	if not is_finite(omega_ground) or not is_finite(u_cmd) or not is_finite(slip_ratio):
		return 0.0
	var s := clampf(slip_ratio, 0.0, 1.0)
	var dir_align := signf(omega_ground * u_cmd)
	return omega_ground * (1.0 + dir_align * WHEELSPIN_ENCODER_GAIN * s)


static func compute_electrical_power_w(bus_v: float, supply_current_a: float) -> float:
	if not is_finite(bus_v) or not is_finite(supply_current_a):
		return 0.0
	return maxf(0.0, bus_v) * maxf(0.0, supply_current_a)


static func step_energy_mwh(energy_mwh: float, power_w: float, dt: float) -> float:
	var base := energy_mwh if is_finite(energy_mwh) else 0.0
	if not is_finite(power_w) or not is_finite(dt) or dt <= 0.0:
		return base
	return base + maxf(0.0, power_w) * dt / 3.6


static func compute_winding_armature_ohm(cfg: RobotConfig) -> float:
	if cfg == null:
		return 2.1818
	return maxf(0.05, cfg.motor_voltage_v / maxf(1e-6, cfg.motor_stall_a))


static func compute_thermal_rate_c_s(
	delta_t_c: float,
	i_left_a: float,
	i_right_a: float,
	r_arm_ohm: float,
	r_th_c_w: float = DEFAULT_THERMAL_R_CW,
	c_th_j_c: float = DEFAULT_THERMAL_C_JC
) -> float:
	if not _all_finite([delta_t_c, i_left_a, i_right_a, r_arm_ohm, r_th_c_w, c_th_j_c]):
		return 0.0
	var p_heat_w := (i_left_a * i_left_a + i_right_a * i_right_a) * maxf(0.0, r_arm_ohm)
	var p_cool_w := delta_t_c / maxf(1e-6, r_th_c_w)
	return (p_heat_w - p_cool_w) / maxf(1e-6, c_th_j_c)


static func step_thermal_delta_c(
	delta_t_c: float,
	i_left_a: float,
	i_right_a: float,
	r_arm_ohm: float,
	dt: float,
	r_th_c_w: float = DEFAULT_THERMAL_R_CW,
	c_th_j_c: float = DEFAULT_THERMAL_C_JC
) -> float:
	var base := maxf(0.0, delta_t_c) if is_finite(delta_t_c) else 0.0
	if not is_finite(dt) or dt <= 0.0:
		return base
	var rate := compute_thermal_rate_c_s(base, i_left_a, i_right_a, r_arm_ohm, r_th_c_w, c_th_j_c)
	return maxf(0.0, base + rate * clampf(dt, 0.0, 0.25))


static func wheel_commands_to_forces(
	cfg: RobotConfig,
	v_cmd_norm: float,
	w_cmd_norm: float,
	current_v_m_s: float,
	current_w_rad_s: float,
	surface_mu: float,
	noise_params: Dictionary = {},
	dyn_state: Dictionary = {}
) -> Dictionary:
	if cfg == null or not _all_finite([v_cmd_norm, w_cmd_norm, current_v_m_s, current_w_rad_s, surface_mu]):
		return _zero_result()

	var wheel_radius_m := (cfg.wheel_diameter_mm * 0.5) * 0.001
	var track_m := cfg.track_mm * 0.001
	var half_track_m := track_m * 0.5
	var carried_tire_kg := maxf(0.0, float(dyn_state.get("carried_tire_mass_kg", 0.0)))
	var mass_kg := cfg.get_total_mass_kg() + carried_tire_kg
	if wheel_radius_m <= 0.0 or half_track_m <= 0.0 or mass_kg <= 0.0:
		return _zero_result()

	var rated_v := maxf(1e-6, cfg.motor_voltage_v)
	var use_noise := (not noise_params.is_empty()) and (not bool(noise_params.get("is_nominal", true)))
	var v_drop := float(noise_params.get("voltage_drop_v", 0.0)) if use_noise else 0.0
	var extra_r := float(noise_params.get("extra_r_ohm", 0.0)) if use_noise else 0.0
	var source_v := maxf(0.0, cfg.source_voltage_v - maxf(0.0, v_drop))
	var r_source := maxf(0.0, cfg.source_resistance_ohm + maxf(0.0, extra_r))
	var limit_a := maxf(1e-6, cfg.driver_current_limit_a)
	var stall_a := maxf(1e-6, cfg.motor_stall_a)
	var no_load_a := clampf(cfg.motor_no_load_a, 0.0, stall_a - 1e-6)
	var stall_torque_nm := maxf(0.0, cfg.motor_stall_kg_cm * 0.0980665)
	var kt := stall_torque_nm / maxf(1e-6, stall_a - no_load_a)

	# Per-side L/R motor asymmetry (k_rpm_per_duty_l/r, motor_scale_l/r, deadband_duty_l/r, tau_s_l/r)
	var scale_l := _resolve_motor_param("motor_scale_l", 1.0, cfg, noise_params, dyn_state, false)
	var scale_r := _resolve_motor_param("motor_scale_r", 1.0, cfg, noise_params, dyn_state, false)
	var k_rpm_l := _resolve_motor_param("k_rpm_per_duty_l", 0.0, cfg, noise_params, dyn_state, true)
	var k_rpm_r := _resolve_motor_param("k_rpm_per_duty_r", 0.0, cfg, noise_params, dyn_state, true)
	var rpm_l := k_rpm_l if k_rpm_l > 0.0 else (cfg.motor_no_load_rpm * maxf(0.1, scale_l))
	var rpm_r := k_rpm_r if k_rpm_r > 0.0 else (cfg.motor_no_load_rpm * maxf(0.1, scale_r))
	var no_load_omega_l := maxf(1e-6, rpm_l * TAU / 60.0)
	var no_load_omega_r := maxf(1e-6, rpm_r * TAU / 60.0)
	var ideal_omega_l := no_load_omega_l / maxf(1e-6, 1.0 - no_load_a / stall_a)
	var ideal_omega_r := no_load_omega_r / maxf(1e-6, 1.0 - no_load_a / stall_a)

	var deadband_l := clampf(_resolve_motor_param("deadband_duty_l", 0.0, cfg, noise_params, dyn_state, true), 0.0, 0.90)
	var deadband_r := clampf(_resolve_motor_param("deadband_duty_r", 0.0, cfg, noise_params, dyn_state, true), 0.0, 0.90)
	var tau_s_l := maxf(0.0, _resolve_motor_param("tau_s_l", 0.0, cfg, noise_params, dyn_state, true))
	var tau_s_r := maxf(0.0, _resolve_motor_param("tau_s_r", 0.0, cfg, noise_params, dyn_state, true))

	var omega_l := (current_v_m_s - half_track_m * current_w_rad_s) / wheel_radius_m
	var omega_r := (current_v_m_s + half_track_m * current_w_rad_s) / wheel_radius_m

	var v_norm := clampf(v_cmd_norm, -1.0, 1.0)
	var w_norm := clampf(w_cmd_norm, -1.0, 1.0)
	var raw_duty_l := v_norm - w_norm
	var raw_duty_r := v_norm + w_norm
	var duty_l := clampf(raw_duty_l, -1.0, 1.0)
	var duty_r := clampf(raw_duty_r, -1.0, 1.0)
	var cmd_saturated := (absf(raw_duty_l) > 1.0 + 1e-9) or (absf(raw_duty_r) > 1.0 + 1e-9)

	var dt_step := maxf(0.0, float(dyn_state.get("dt", 0.0)))
	if dt_step > 0.0 and dyn_state.has("prev_duty_l") and tau_s_l > 0.0:
		var alpha_l := dt_step / (tau_s_l + dt_step)
		duty_l = lerpf(clampf(float(dyn_state["prev_duty_l"]), -1.0, 1.0), duty_l, alpha_l)
	if dt_step > 0.0 and dyn_state.has("prev_duty_r") and tau_s_r > 0.0:
		var alpha_r := dt_step / (tau_s_r + dt_step)
		duty_r = lerpf(clampf(float(dyn_state["prev_duty_r"]), -1.0, 1.0), duty_r, alpha_r)

	var lagged_duty_l := duty_l
	var lagged_duty_r := duty_r

	var eff_duty_l := duty_l
	if deadband_l > 0.0:
		eff_duty_l = 0.0 if absf(duty_l) <= deadband_l else signf(duty_l) * (absf(duty_l) - deadband_l)
	var eff_duty_r := duty_r
	if deadband_r > 0.0:
		eff_duty_r = 0.0 if absf(duty_r) <= deadband_r else signf(duty_r) * (absf(duty_r) - deadband_r)

	var bus_v := source_v
	var i_l := 0.0
	var i_r := 0.0
	var supply_a := 0.0
	for _iter in range(BUS_ITERATIONS):
		i_l = clampf(stall_a * (eff_duty_l * bus_v / rated_v - omega_l / ideal_omega_l), -limit_a, limit_a)
		i_r = clampf(stall_a * (eff_duty_r * bus_v / rated_v - omega_r / ideal_omega_r), -limit_a, limit_a)
		supply_a = maxf(0.0, eff_duty_l * i_l) + maxf(0.0, eff_duty_r * i_r)
		bus_v = maxf(0.0, source_v - r_source * supply_a)

	i_l = clampf(stall_a * (eff_duty_l * bus_v / rated_v - omega_l / ideal_omega_l), -limit_a, limit_a)
	i_r = clampf(stall_a * (eff_duty_r * bus_v / rated_v - omega_r / ideal_omega_r), -limit_a, limit_a)
	supply_a = maxf(0.0, eff_duty_l * i_l) + maxf(0.0, eff_duty_r * i_r)

	var torque_l := _motor_output_torque(i_l, omega_l, kt, no_load_a)
	var torque_r := _motor_output_torque(i_r, omega_r, kt, no_load_a)

	var raw_force_l := torque_l / wheel_radius_m
	var raw_force_r := torque_r / wheel_radius_m

	# Dynamic longitudinal (ax) + lateral (ay = v * w) normal load transfer & elliptic friction circle
	var mu_long := maxf(0.0, surface_mu)
	var mu_lat := mu_long * maxf(0.1, float(dyn_state.get("mu_lat_scale", 1.0)))

	var default_h_com := cfg.deck_height_mm * 0.001 + 0.025
	var com_v: Variant = dyn_state.get("com_local_m", Vector3(0.0, default_h_com, 0.0))
	var com_local := com_v as Vector3 if (com_v is Vector3) else Vector3(0.0, default_h_com, 0.0)
	var h_com := clampf(com_local.y if is_finite(com_local.y) else default_h_com, 0.01, 0.25)
	var wheelbase_m := maxf(0.06, 0.78 * cfg.chassis_length_in * RobotConfig.IN_TO_M)

	var ax_m_s2 := float(dyn_state.get("ax_m_s2", 0.0)) if is_finite(float(dyn_state.get("ax_m_s2", 0.0))) else 0.0
	var ay_m_s2 := float(dyn_state.get("ay_m_s2", current_v_m_s * current_w_rad_s))
	if not is_finite(ay_m_s2):
		ay_m_s2 = current_v_m_s * current_w_rad_s

	var n_base := clampf(cfg.driven_weight_fraction, 0.1, 1.0) * mass_kg * RobotConfig.G_MPS2
	var delta_n_long := -mass_kg * ax_m_s2 * (h_com / wheelbase_m)
	var n_driven_total := clampf(n_base + delta_n_long, 0.10 * mass_kg * RobotConfig.G_MPS2, mass_kg * RobotConfig.G_MPS2)

	var delta_n_lat := mass_kg * ay_m_s2 * (h_com / maxf(0.04, track_m))
	var normal_l_n := clampf(0.5 * n_driven_total - delta_n_lat, 0.02 * n_driven_total, 0.98 * n_driven_total)
	var normal_r_n := clampf(0.5 * n_driven_total + delta_n_lat, 0.02 * n_driven_total, 0.98 * n_driven_total)

	var current_lat := float(dyn_state.get("current_lat_m_s", 0.0)) if is_finite(float(dyn_state.get("current_lat_m_s", 0.0))) else 0.0
	var lat_req_total := float(dyn_state.get("total_lat_force_n", mass_kg * ay_m_s2 - current_lat * mass_kg * 28.0))
	if not is_finite(lat_req_total):
		lat_req_total = mass_kg * ay_m_s2
	var n_sum := maxf(1e-6, normal_l_n + normal_r_n)
	var f_lat_l := clampf(lat_req_total * (normal_l_n / n_sum), -mu_lat * normal_l_n, mu_lat * normal_l_n)
	var f_lat_r := clampf(lat_req_total * (normal_r_n / n_sum), -mu_lat * normal_r_n, mu_lat * normal_r_n)
	if dyn_state.has("lat_force_l_n") and is_finite(float(dyn_state["lat_force_l_n"])):
		f_lat_l = clampf(float(dyn_state["lat_force_l_n"]), -mu_lat * normal_l_n, mu_lat * normal_l_n)
	if dyn_state.has("lat_force_r_n") and is_finite(float(dyn_state["lat_force_r_n"])):
		f_lat_r = clampf(float(dyn_state["lat_force_r_n"]), -mu_lat * normal_r_n, mu_lat * normal_r_n)

	var lat_ratio_l := f_lat_l / maxf(1e-6, mu_lat * normal_l_n)
	var lat_ratio_r := f_lat_r / maxf(1e-6, mu_lat * normal_r_n)
	var long_cap_l := mu_long * normal_l_n * sqrt(maxf(0.0, 1.0 - lat_ratio_l * lat_ratio_l))
	var long_cap_r := mu_long * normal_r_n * sqrt(maxf(0.0, 1.0 - lat_ratio_r * lat_ratio_r))
	var traction_cap_n := 0.5 * (long_cap_l + long_cap_r)

	var left_force_n := clampf(raw_force_l, -long_cap_l, long_cap_l)
	var right_force_n := clampf(raw_force_r, -long_cap_r, long_cap_r)

	var slip_ratio_l := clampf(absf(raw_force_l - left_force_n) / absf(raw_force_l), 0.0, 1.0) if absf(raw_force_l) > 1e-9 else 0.0
	var slip_ratio_r := clampf(absf(raw_force_r - right_force_n) / absf(raw_force_r), 0.0, 1.0) if absf(raw_force_r) > 1e-9 else 0.0
	var demanded_total := absf(raw_force_l) + absf(raw_force_r)
	var excess_total := absf(raw_force_l - left_force_n) + absf(raw_force_r - right_force_n)
	var slip_ratio := excess_total / demanded_total if demanded_total > 1e-9 else 0.0

	var omega_enc_l := compute_slipped_encoder_omega(omega_l, eff_duty_l, slip_ratio_l)
	var omega_enc_r := compute_slipped_encoder_omega(omega_r, eff_duty_r, slip_ratio_r)

	var current_saturated := (absf(i_l) >= limit_a - 1e-6) or (absf(i_r) >= limit_a - 1e-6)
	var traction_saturated := (absf(raw_force_l) > long_cap_l + 1e-6) or (absf(raw_force_r) > long_cap_r + 1e-6)
	var saturated := cmd_saturated or current_saturated or traction_saturated

	var forward_force_n := left_force_n + right_force_n
	var yaw_torque_nm := half_track_m * (right_force_n - left_force_n)
	var power_w := compute_electrical_power_w(bus_v, supply_a)
	var r_arm := compute_winding_armature_ohm(cfg)
	var i2r_heat_w := (i_l * i_l + i_r * i_r) * r_arm

	return {
		"left_force_n": left_force_n,
		"right_force_n": right_force_n,
		"bus_v": bus_v,
		"current_a": supply_a,
		"saturated": saturated,
		"slip_ratio": slip_ratio,
		"slip_ratio_l": slip_ratio_l,
		"slip_ratio_r": slip_ratio_r,
		"forward_force_n": forward_force_n,
		"yaw_torque_nm": yaw_torque_nm,
		"left_current_a": i_l,
		"right_current_a": i_r,
		"left_torque_nm": torque_l,
		"right_torque_nm": torque_r,
		"traction_cap_n": traction_cap_n,
		"long_cap_l_n": long_cap_l,
		"long_cap_r_n": long_cap_r,
		"normal_l_n": normal_l_n,
		"normal_r_n": normal_r_n,
		"lat_force_l_n": f_lat_l,
		"lat_force_r_n": f_lat_r,
		"lat_force_total_n": f_lat_l + f_lat_r,
		"lat_cap_total_n": mu_lat * n_sum,
		"omega_ground_l": omega_l,
		"omega_ground_r": omega_r,
		"omega_enc_l": omega_enc_l,
		"omega_enc_r": omega_enc_r,
		"eff_duty_l": eff_duty_l,
		"eff_duty_r": eff_duty_r,
		"lagged_duty_l": lagged_duty_l,
		"lagged_duty_r": lagged_duty_r,
		"power_w": power_w,
		"i2r_heat_w": i2r_heat_w,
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
		"slip_ratio_l": 0.0,
		"slip_ratio_r": 0.0,
		"forward_force_n": 0.0,
		"yaw_torque_nm": 0.0,
		"left_current_a": 0.0,
		"right_current_a": 0.0,
		"left_torque_nm": 0.0,
		"right_torque_nm": 0.0,
		"traction_cap_n": 0.0,
		"long_cap_l_n": 0.0,
		"long_cap_r_n": 0.0,
		"normal_l_n": 0.0,
		"normal_r_n": 0.0,
		"lat_force_l_n": 0.0,
		"lat_force_r_n": 0.0,
		"lat_force_total_n": 0.0,
		"lat_cap_total_n": 0.0,
		"omega_ground_l": 0.0,
		"omega_ground_r": 0.0,
		"omega_enc_l": 0.0,
		"omega_enc_r": 0.0,
		"eff_duty_l": 0.0,
		"eff_duty_r": 0.0,
		"lagged_duty_l": 0.0,
		"lagged_duty_r": 0.0,
		"power_w": 0.0,
		"i2r_heat_w": 0.0,
	}
