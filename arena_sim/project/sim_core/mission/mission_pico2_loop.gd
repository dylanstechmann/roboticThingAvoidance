class_name MissionPico2Loop
extends RefCounted

## True 200 Hz (5.0 ms accumulator) Pico 2 DriveShaper + x1 quantized encoder
## wheel PI + 16-bit PWM loop extracted from MissionController.
## Matches firmware/pico2/drive.py, motor.py, and runner_cal.py to < 1e-4.

const PICO2_DT_S := 0.005
const RAD_S_TO_RPM := 60.0 / TAU

var shaper_speed_m_s: float = 0.0
var shaper_yaw_rad_s: float = 0.0
var pi_int_l: float = 0.0
var pi_int_r: float = 0.0
var pi_out_l: float = 0.0
var pi_out_r: float = 0.0
var last_duty_l: float = 0.0
var last_duty_r: float = 0.0
var last_target_rpm_l: float = 0.0
var last_target_rpm_r: float = 0.0
var enc_accum: Vector2 = Vector2.ZERO
var enc_counts: Vector2i = Vector2i.ZERO
var accum_s: float = 0.0
var carry_enc: Vector2 = Vector2.ZERO
var tick_count: int = 0
var prev_phase: String = ""
var prev_rec_phase: String = ""
var prev_exch_sub: String = ""


func reset() -> void:
	shaper_speed_m_s = 0.0
	shaper_yaw_rad_s = 0.0
	pi_int_l = 0.0
	pi_int_r = 0.0
	pi_out_l = 0.0
	pi_out_r = 0.0
	last_duty_l = 0.0
	last_duty_r = 0.0
	last_target_rpm_l = 0.0
	last_target_rpm_r = 0.0
	enc_accum = Vector2.ZERO
	enc_counts = Vector2i.ZERO
	accum_s = 0.0
	carry_enc = Vector2.ZERO
	tick_count = 0
	prev_phase = ""
	prev_rec_phase = ""
	prev_exch_sub = ""


func step_loop(
	v_cmd: float,
	w_cmd: float,
	cur_v_m_s: float,
	cur_w_rad_s: float,
	dt: float,
	cfg: RobotConfig,
	hw_noise: Dictionary,
	v_max_in_s: float,
	w_max_rad_s: float,
	ext_enc_delta: Variant = null
) -> Vector2:
	if dt <= 0.0:
		return Vector2(v_cmd, w_cmd)
	var eff_cfg := cfg if cfg != null else RobotConfig.new()
	var wheel_r_m := maxf(0.005, (eff_cfg.wheel_diameter_mm * 0.5) * 0.001)
	var half_track_m := maxf(0.02, (eff_cfg.track_mm * 0.5) * 0.001)
	var cpr_x1 := maxf(1.0, float(eff_cfg.motor_output_cpr) * 0.25)

	# DriveShaper params matching firmware/pico2/config.py + drive.py
	var max_wheel_rpm := maxf(10.0, eff_cfg.motor_no_load_rpm * (eff_cfg.source_voltage_v / maxf(1e-6, eff_cfg.motor_voltage_v)) * 0.8)
	var max_wheel_speed_m_s := max_wheel_rpm / RAD_S_TO_RPM * wheel_r_m
	var max_accel := 0.6
	var max_brake := 1.0
	var max_yaw_accel := 4.5

	var req_v_m_s := clampf(v_cmd, -1.0, 1.0) * v_max_in_s * RobotConfig.IN_TO_M
	var req_w_rad_s := clampf(w_cmd, -1.0, 1.0) * w_max_rad_s

	# WheelSpeedController params matching firmware/pico2/motor.py (strictly parity-exact: kff=1/150, kp=0.004, ki=0.03)
	var k_rpm_l := float(hw_noise.get("k_rpm_per_duty_l", 0.0)) if not hw_noise.is_empty() else 0.0
	var k_rpm_r := float(hw_noise.get("k_rpm_per_duty_r", 0.0)) if not hw_noise.is_empty() else 0.0
	if k_rpm_l <= 0.0 and eff_cfg.k_rpm_per_duty_l > 0.0:
		k_rpm_l = eff_cfg.k_rpm_per_duty_l
	if k_rpm_r <= 0.0 and eff_cfg.k_rpm_per_duty_r > 0.0:
		k_rpm_r = eff_cfg.k_rpm_per_duty_r
	var max_rpm_l := k_rpm_l if k_rpm_l > 0.0 else eff_cfg.motor_no_load_rpm
	var max_rpm_r := k_rpm_r if k_rpm_r > 0.0 else eff_cfg.motor_no_load_rpm
	var kff_l := 1.0 / maxf(1.0, max_rpm_l)
	var kff_r := 1.0 / maxf(1.0, max_rpm_r)
	var raw_db_l := float(hw_noise.get("deadband_duty_l", 0.0)) if not hw_noise.is_empty() else 0.0
	var raw_db_r := float(hw_noise.get("deadband_duty_r", 0.0)) if not hw_noise.is_empty() else 0.0
	if absf(raw_db_l) <= 1e-9 and absf(eff_cfg.deadband_duty_l) > 1e-9:
		raw_db_l = eff_cfg.deadband_duty_l
	if absf(raw_db_r) <= 1e-9 and absf(eff_cfg.deadband_duty_r) > 1e-9:
		raw_db_r = eff_cfg.deadband_duty_r
	var static_l := clampf(raw_db_l, 0.0, 0.9)
	var static_r := clampf(raw_db_r, 0.0, 0.9)
	var kp := 0.004
	var ki := 0.03
	var max_slew := 4.0

	# True 200 Hz (5.0 ms) accumulator across 120 Hz (8.333 ms) ticks with count-conserving slipped encoder feedback
	var has_ext_enc := ext_enc_delta is Vector2
	var ext_enc_rate := (ext_enc_delta as Vector2) / dt if has_ext_enc else Vector2.ZERO
	var prev_accum := accum_s
	accum_s += dt
	var n_ticks := int(floor((accum_s + 1e-9) / PICO2_DT_S))
	if n_ticks <= 0:
		if has_ext_enc:
			carry_enc += ext_enc_delta as Vector2
		return Vector2(
			clampf(0.5 * (last_duty_l + last_duty_r), -1.0, 1.0),
			clampf(0.5 * (last_duty_r - last_duty_l), -1.0, 1.0)
		)

	var sub_dt := PICO2_DT_S
	for ti in range(n_ticks):
		accum_s = maxf(0.0, accum_s - PICO2_DT_S)
		tick_count += 1
		# 1. DriveShaper._fit & coupled accel/yaw budget
		var tgt_v := req_v_m_s
		var tgt_w := req_w_rad_s
		var fastest_tgt := absf(tgt_v) + half_track_m * absf(tgt_w)
		if fastest_tgt > max_wheel_speed_m_s and fastest_tgt > 1e-9:
			var sc := max_wheel_speed_m_s / fastest_tgt
			tgt_v *= sc
			tgt_w *= sc
		var slowing := (tgt_v * shaper_speed_m_s < 0.0) or (absf(tgt_v) < absf(shaper_speed_m_s))
		var speed_step := (max_brake if slowing else max_accel) * sub_dt
		var yaw_step := max_yaw_accel * sub_dt
		var dv := clampf(tgt_v - shaper_speed_m_s, -speed_step, speed_step)
		var dw := clampf(tgt_w - shaper_yaw_rad_s, -yaw_step, yaw_step)
		var load := absf(dv) / maxf(1e-9, speed_step) + absf(dw) / maxf(1e-9, yaw_step)
		if load > 1.0:
			dv /= load
			dw /= load
		var nv := shaper_speed_m_s + dv
		var nw := shaper_yaw_rad_s + dw
		var fastest_n := absf(nv) + half_track_m * absf(nw)
		if fastest_n > max_wheel_speed_m_s and fastest_n > 1e-9:
			var scn := max_wheel_speed_m_s / fastest_n
			nv *= scn
			nw *= scn
		shaper_speed_m_s = nv
		shaper_yaw_rad_s = nw

		var target_rpm_l := ((nv - half_track_m * nw) / wheel_r_m) * RAD_S_TO_RPM
		var target_rpm_r := ((nv + half_track_m * nw) / wheel_r_m) * RAD_S_TO_RPM
		last_target_rpm_l = target_rpm_l
		last_target_rpm_r = target_rpm_r

		# 2. Quantized encoder rpm measurement (prefer real slipped encoder_delta, fallback to body kinematics)
		if has_ext_enc:
			var tick_enc := Vector2.ZERO
			if ti == 0:
				var take_dt := maxf(0.0, PICO2_DT_S - prev_accum)
				tick_enc = carry_enc + ext_enc_rate * take_dt
				carry_enc = Vector2.ZERO
			else:
				tick_enc = ext_enc_rate * PICO2_DT_S
			enc_accum += tick_enc
		else:
			var omega_l := (cur_v_m_s - half_track_m * cur_w_rad_s) / wheel_r_m
			var omega_r := (cur_v_m_s + half_track_m * cur_w_rad_s) / wheel_r_m
			enc_accum.x += (omega_l * sub_dt / TAU) * cpr_x1
			enc_accum.y += (omega_r * sub_dt / TAU) * cpr_x1
		var cl := int(floor(enc_accum.x))
		var cr := int(floor(enc_accum.y))
		var dc_l := float(cl - enc_counts.x)
		var dc_r := float(cr - enc_counts.y)
		enc_counts = Vector2i(cl, cr)
		var meas_rpm_l := (dc_l / cpr_x1 / sub_dt) * 60.0
		var meas_rpm_r := (dc_r / cpr_x1 / sub_dt) * 60.0

		# 3. Left/Right PI WheelSpeedController with anti-windup & 16-bit PWM quantization
		var des_l := 0.0
		if absf(target_rpm_l) <= 1e-9:
			pi_int_l = 0.0
			des_l = 0.0
		else:
			var err_l := target_rpm_l - meas_rpm_l
			var ff_l := kff_l * target_rpm_l + (static_l if target_rpm_l > 0.0 else -static_l)
			var cand_l := pi_int_l + ki * err_l * sub_dt
			var unsat_l := ff_l + kp * err_l + cand_l
			if (unsat_l > 1.0 and err_l > 0.0) or (unsat_l < -1.0 and err_l < 0.0):
				cand_l = pi_int_l
			pi_int_l = cand_l
			des_l = clampf(ff_l + kp * err_l + pi_int_l, -1.0, 1.0)
		var max_step_pwm := max_slew * sub_dt
		pi_out_l = clampf(des_l, pi_out_l - max_step_pwm, pi_out_l + max_step_pwm)

		var des_r := 0.0
		if absf(target_rpm_r) <= 1e-9:
			pi_int_r = 0.0
			des_r = 0.0
		else:
			var err_r := target_rpm_r - meas_rpm_r
			var ff_r := kff_r * target_rpm_r + (static_r if target_rpm_r > 0.0 else -static_r)
			var cand_r := pi_int_r + ki * err_r * sub_dt
			var unsat_r := ff_r + kp * err_r + cand_r
			if (unsat_r > 1.0 and err_r > 0.0) or (unsat_r < -1.0 and err_r < 0.0):
				cand_r = pi_int_r
			pi_int_r = cand_r
			des_r = clampf(ff_r + kp * err_r + pi_int_r, -1.0, 1.0)
		pi_out_r = clampf(des_r, pi_out_r - max_step_pwm, pi_out_r + max_step_pwm)

		# 16-bit PWM quantization
		last_duty_l = roundf(pi_out_l * 65535.0) / 65535.0
		last_duty_r = roundf(pi_out_r * 65535.0) / 65535.0

	if has_ext_enc:
		carry_enc = ext_enc_rate * accum_s

	var out_v := clampf(0.5 * (last_duty_l + last_duty_r), -1.0, 1.0)
	var out_w := clampf(0.5 * (last_duty_r - last_duty_l), -1.0, 1.0)
	return Vector2(out_v, out_w)
