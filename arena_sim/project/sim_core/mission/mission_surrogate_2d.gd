class_name MissionSurrogate2D
extends RefCounted
## Extracted 80 Hz (4x substepped 2.5D) browser surrogate kinematics & SAT
## rigid-body contact solver for MissionController.
##
## Keeps all _sim_* fields on MissionController for 100% backward compatibility
## and bitwise fast_eval_mode CRN parity while isolating collision math and
## plush impulse dynamics into a focused module.


static func step_internal_kinematics(
	mc: MissionController,
	v_cmd: float,
	w_cmd: float,
	lift_target_m: float,
	gate_target_open: float,
	dt: float
) -> void:
	if dt <= 0.0:
		return
	var eff_cfg: RobotConfig = mc._cfg if mc._cfg != null else RobotConfig.new()
	var substeps := (
		maxi(1, int(roundf(dt / MissionController.PICO2_DT_S)))
		if mc.pico2_firmware_loop_enabled
		else maxi(1, int(ceilf(dt * 80.0 - 1e-6)))
	)
	var sub_dt := dt / float(substeps)

	mc._sim_wall_contact_tick = false
	mc._sim_pit_wall_contact_tick = false
	mc._sim_vehicle_contact_tick = false
	mc._sim_last_enc_delta = Vector2.ZERO

	var mj := eff_cfg.to_mujoco_params()
	var base_mass_kg := maxf(0.1, float(mj.get("total_mass_kg", eff_cfg.get_total_mass_kg())))
	var base_inertia := maxf(1e-4, float(mj.get("yaw_inertia_kg_m2", 0.015)))
	var base_com_v: Variant = mj.get("com_local_m", Vector3(0.0, 0.04, 0.0))
	var base_com: Vector3 = base_com_v as Vector3 if (base_com_v is Vector3) else Vector3(0.0, 0.04, 0.0)
	var tire_kg := (mc._world.tire_mass_g * 0.001) if mc._world != null else 0.078
	var carried_count := (1 if mc._red_tire_carried else 0) + (1 if mc._blue_tire_carried else 0)
	var carried_tire_kg := float(carried_count) * tire_kg
	var eff_mass := base_mass_kg + carried_tire_kg
	var pocket_x_m := minf(0.082, maxf(0.050, 0.5 * eff_cfg.chassis_length_in * RobotConfig.IN_TO_M - 0.044))
	var eff_inertia := base_inertia + carried_tire_kg * pocket_x_m * pocket_x_m
	var eff_com := base_com
	if carried_tire_kg > 0.0:
		var pocket_pos := Vector3(pocket_x_m, mc._sim_lift_m + 0.016, 0.0)
		eff_com = (base_mass_kg * base_com + carried_tire_kg * pocket_pos) / eff_mass

	var mu_eff := eff_cfg.surface_mu
	if not mc._hw_noise.is_empty() and not bool(mc._hw_noise.get("is_nominal", true)):
		mu_eff = maxf(0.05, eff_cfg.surface_mu * float(mc._hw_noise.get("surface_mu_scale", 1.0)))

	var cpr_x1 := maxf(1.0, float(eff_cfg.motor_output_cpr) * 0.25)
	var r_arm := RobotDynamics.compute_winding_armature_ohm(eff_cfg)
	var barriers: Array = mc._world.get_physical_barriers_readonly() if mc._world != null else []
	var is_round := eff_cfg.chassis_shape == "round"
	var robot_r_in := 0.5 * eff_cfg.chassis_width_in
	var robot_hl_in := 0.5 * eff_cfg.chassis_length_in
	var robot_hw_in := 0.5 * eff_cfg.chassis_width_in
	var plush_mass_scale := (
		float(mc._hw_noise.get("plush_mass_scale", 1.0))
		if (not mc._hw_noise.is_empty() and not bool(mc._hw_noise.get("is_nominal", true)))
		else 1.0
	)
	var plush_fric_scale := (
		float(mc._hw_noise.get("plush_friction_scale", 1.0))
		if (not mc._hw_noise.is_empty() and not bool(mc._hw_noise.get("is_nominal", true)))
		else 1.0
	)
	var eff_plush_mass := maxf(0.05, MissionController.PLUSH_MASS_KG * plush_mass_scale)
	var eff_plush_mu := maxf(0.10, MissionController.PLUSH_MU * plush_fric_scale)

	for _si in range(substeps):
		var eff_v_cmd := clampf(v_cmd, -1.0, 1.0)
		var eff_w_cmd := clampf(w_cmd, -1.0, 1.0)
		if mc.pico2_firmware_loop_enabled:
			var shaped := mc._step_pico2_firmware_loop(eff_v_cmd, eff_w_cmd, mc._sim_vx_m_s, mc._sim_w_rad_s, sub_dt)
			eff_v_cmd = float(shaped.x)
			eff_w_cmd = float(shaped.y)

		var prev_vx := mc._sim_vx_m_s
		var dyn_state := {
			"ax_m_s2": clampf((mc._sim_vx_m_s - mc._sim_prev_vx_m_s) / maxf(1e-4, sub_dt), -25.0, 25.0),
			"current_lat_m_s": mc._sim_vy_m_s,
			"carried_tire_mass_kg": carried_tire_kg,
			"com_local_m": eff_com,
			"prev_duty_l": mc._sim_prev_duty_lr.x,
			"prev_duty_r": mc._sim_prev_duty_lr.y,
			"dt": sub_dt,
		}
		var dyn := RobotDynamics.wheel_commands_to_forces(
			eff_cfg, eff_v_cmd, eff_w_cmd, mc._sim_vx_m_s, mc._sim_w_rad_s, mu_eff, mc._hw_noise, dyn_state
		)
		mc._sim_last_drive_forces = dyn
		mc._sim_prev_duty_lr = Vector2(float(dyn.get("lagged_duty_l", 0.0)), float(dyn.get("lagged_duty_r", 0.0)))
		mc._sim_energy_mwh = RobotDynamics.step_energy_mwh(mc._sim_energy_mwh, float(dyn.get("power_w", 0.0)), sub_dt)
		mc._sim_thermal_delta_t_c = RobotDynamics.step_thermal_delta_c(
			mc._sim_thermal_delta_t_c,
			float(dyn.get("left_current_a", 0.0)),
			float(dyn.get("right_current_a", 0.0)),
			r_arm,
			sub_dt
		)

		var fwd_force := float(dyn.get("forward_force_n", 0.0))
		var yaw_torque := float(dyn.get("yaw_torque_nm", 0.0))
		var roll_n := eff_cfg.rolling_resistance_coeff * eff_mass * RobotConfig.G_MPS2 * tanh(mc._sim_vx_m_s / 0.03)
		if absf(eff_v_cmd) < 1e-4 and absf(mc._sim_vx_m_s) < 0.04:
			fwd_force -= mc._sim_vx_m_s * eff_mass * 16.0
		if absf(eff_w_cmd) < 1e-4 and absf(mc._sim_w_rad_s) < 0.08:
			yaw_torque -= mc._sim_w_rad_s * 0.25

		var max_lat_force := float(dyn.get("lat_cap_total_n", mu_eff * eff_cfg.driven_weight_fraction * eff_mass * RobotConfig.G_MPS2))
		var lat_force := clampf(-mc._sim_vy_m_s * eff_mass * 28.0, -max_lat_force, max_lat_force)

		var ax_m_s2 := (fwd_force - roll_n) / eff_mass + mc._sim_vy_m_s * mc._sim_w_rad_s
		var ay_m_s2 := lat_force / eff_mass - mc._sim_vx_m_s * mc._sim_w_rad_s
		var alpha_rad_s2 := yaw_torque / eff_inertia
		mc._sim_vx_m_s = (mc._sim_vx_m_s + ax_m_s2 * sub_dt) * maxf(0.0, 1.0 - 0.05 * sub_dt)
		mc._sim_vy_m_s = (mc._sim_vy_m_s + ay_m_s2 * sub_dt) * maxf(0.0, 1.0 - 0.05 * sub_dt)
		mc._sim_w_rad_s = (mc._sim_w_rad_s + alpha_rad_s2 * sub_dt) * maxf(0.0, 1.0 - 0.15 * sub_dt)

		# Slipped quadrature encoders matching RobotRig3D
		var omega_enc_l := float(dyn.get("omega_enc_l", 0.0))
		var omega_enc_r := float(dyn.get("omega_enc_r", 0.0))
		mc._sim_enc_accum.x += (omega_enc_l * sub_dt / TAU) * cpr_x1
		mc._sim_enc_accum.y += (omega_enc_r * sub_dt / TAU) * cpr_x1
		var new_cl := int(floor(mc._sim_enc_accum.x))
		var new_cr := int(floor(mc._sim_enc_accum.y))
		mc._sim_last_enc_delta += Vector2(float(new_cl - mc._sim_enc_counts.x), float(new_cr - mc._sim_enc_counts.y))
		mc._sim_enc_counts = Vector2i(new_cl, new_cr)

		# Integrate world pose
		var th_mid := mc._sim_pose_in.z + 0.5 * mc._sim_w_rad_s * sub_dt
		var c_m := cos(th_mid)
		var s_m := sin(th_mid)
		var vx_in_s := mc._sim_vx_m_s * RobotConfig.M_TO_IN
		var vy_in_s := mc._sim_vy_m_s * RobotConfig.M_TO_IN
		mc._sim_pose_in.x += (vx_in_s * c_m - vy_in_s * s_m) * sub_dt
		mc._sim_pose_in.y += (vx_in_s * s_m + vy_in_s * c_m) * sub_dt
		mc._sim_pose_in.z = SensorSuite.wrap_angle(mc._sim_pose_in.z + mc._sim_w_rad_s * sub_dt)

		# Resolve rigid-barrier sliding contact impulses
		for b in barriers:
			if not (b is Dictionary):
				continue
			var bd := b as Dictionary
			var mtv := sat_robot_vs_aabb(mc._sim_pose_in, is_round, robot_r_in, robot_hl_in, robot_hw_in, bd)
			if mtv.z > 0.0:
				var nrm := Vector2(mtv.x, mtv.y)
				var b_kind := str(bd.get("kind", "wall"))
				var bx0 := float(bd.get("x0", 0.0))
				var bx1 := float(bd.get("x1", 96.0))
				if b_kind == "wall" and (bx1 <= 28.5 or (bx0 < 28.0 and bx1 > 28.0 and mc._sim_pose_in.x <= 28.0)):
					mc._sim_pit_wall_contact_tick = true
				else:
					mc._sim_wall_contact_tick = true
				mc._sim_pose_in.x += nrm.x * mtv.z
				mc._sim_pose_in.y += nrm.y * mtv.z
				apply_world_sliding_impulse(mc, nrm, eff_mass, eff_inertia, 0.25)

		# Resolve 2D friction-damped movable plush impulse displacement
		if not mc._sim_plush_live.is_empty():
			for pi in range(mc._sim_plush_live.size()):
				var po: Dictionary = mc._sim_plush_live[pi]
				var p_mtv := sat_robot_vs_obb(mc._sim_pose_in, is_round, robot_r_in, robot_hl_in, robot_hw_in, po)
				if p_mtv.z > 0.0:
					mc._sim_vehicle_contact_tick = true
					var nrm_p := Vector2(p_mtv.x, p_mtv.y)
					if mc._movable_plush:
						var inv_mr := 1.0 / eff_mass
						var inv_mp := 1.0 / eff_plush_mass
						var inv_sum := inv_mr + inv_mp
						var sep_r := p_mtv.z * (inv_mr / inv_sum)
						var sep_p := p_mtv.z * (inv_mp / inv_sum)
						mc._sim_pose_in.x += nrm_p.x * sep_r
						mc._sim_pose_in.y += nrm_p.y * sep_r
						po["cx_in"] = float(po.get("cx_in", 0.0)) - nrm_p.x * sep_p
						po["cy_in"] = float(po.get("cy_in", 0.0)) - nrm_p.y * sep_p
						apply_plush_pair_impulse(mc, nrm_p, eff_mass, eff_inertia, po, eff_plush_mass, eff_plush_mu)
					else:
						mc._sim_pose_in.x += nrm_p.x * p_mtv.z
						mc._sim_pose_in.y += nrm_p.y * p_mtv.z
						apply_world_sliding_impulse(mc, nrm_p, eff_mass, eff_inertia, 0.35)

			if mc._movable_plush:
				var decel_m_s2 := eff_plush_mu * RobotConfig.G_MPS2
				for po2 in mc._sim_plush_live:
					var pvx := float(po2.get("vx_m_s", 0.0))
					var pvy := float(po2.get("vy_m_s", 0.0))
					var pw := float(po2.get("w_rad_s", 0.0))
					if absf(pvx) > 1e-6 or absf(pvy) > 1e-6 or absf(pw) > 1e-6:
						po2["cx_in"] = float(po2.get("cx_in", 0.0)) + pvx * RobotConfig.M_TO_IN * sub_dt
						po2["cy_in"] = float(po2.get("cy_in", 0.0)) + pvy * RobotConfig.M_TO_IN * sub_dt
						po2["yaw_rad"] = SensorSuite.wrap_angle(float(po2.get("yaw_rad", 0.0)) + pw * sub_dt)
						var pspd := sqrt(pvx * pvx + pvy * pvy)
						if pspd > 1e-6:
							var new_pspd := maxf(0.0, pspd - decel_m_s2 * sub_dt)
							var s_f := new_pspd / pspd
							po2["vx_m_s"] = pvx * s_f
							po2["vy_m_s"] = pvy * s_f
						var w_drop := (decel_m_s2 / 0.08) * sub_dt
						po2["w_rad_s"] = move_toward(pw, 0.0, w_drop)
						clamp_plush_against_barriers(po2, barriers)

		mc._sim_lift_m = move_toward(mc._sim_lift_m, lift_target_m, 0.12 * sub_dt)
		mc._sim_gate_open = move_toward(mc._sim_gate_open, gate_target_open, 3.0 * sub_dt)

		# Virtual physical tire drop & intake alignment tolerance enforcement
		if mc.physical_exchange:
			if mc._red_tire_carried:
				mc._sim_red_tire_pos_in = Vector2(mc._sim_pose_in.x, mc._sim_pose_in.y)
			if mc._phase == "EXCHANGE":
				if mc._exchange_subphase == "back_off_red" and mc._red_tire_carried:
					var pocket_off_r := minf(MissionController.FORK_POCKET_OFFSET_IN, maxf(1.97, 0.5 * eff_cfg.chassis_length_in - 1.732))
					mc._sim_red_tire_pos_in = Vector2(mc._sim_pose_in.x, mc._sim_pose_in.y) + Vector2(cos(mc._sim_pose_in.z), sin(mc._sim_pose_in.z)) * pocket_off_r
				var al := mc.evaluate_intake_alignment(mc._sim_pose_in, mc._sim_blue_tire_pos_in)
				if bool(al["aligned"]):
					mc._sim_blue_tire_in_intake = true
				elif mc._exchange_subphase in ["insert_mandrel", "close_gate", "lift_blue"] and mc._sim_blue_tire_in_intake and not bool(al.get("bare_floor_blocked", false)):
					mc._sim_blue_tire_in_intake = (float(al["lat_err_in"]) <= float(al["lat_tol_in"]) * 1.35)
				else:
					mc._sim_blue_tire_in_intake = false
				if mc._exchange_subphase == "lift_blue" and mc._sim_lift_m >= 0.035 and mc._sim_blue_tire_in_intake and mc._sim_virtual_exchange_success:
					mc._blue_tire_carried = true
			if mc._blue_tire_carried:
				mc._sim_blue_tire_pos_in = Vector2(mc._sim_pose_in.x, mc._sim_pose_in.y)

		mc._sim_prev_vx_m_s = prev_vx

	mc._sim_v_in_s = mc._sim_vx_m_s * RobotConfig.M_TO_IN


static func sat_robot_vs_aabb(
	pose_in: Vector3,
	is_round: bool,
	radius_in: float,
	hl_in: float,
	hw_in: float,
	barrier: Dictionary
) -> Vector3:
	var bx0 := float(barrier.get("x0", 0.0))
	var by0 := float(barrier.get("y0", 0.0))
	var bx1 := float(barrier.get("x1", 0.0))
	var by1 := float(barrier.get("y1", 0.0))
	var ax0 := minf(bx0, bx1)
	var ax1 := maxf(bx0, bx1)
	var ay0 := minf(by0, by1)
	var ay1 := maxf(by0, by1)
	var dyaw := float(barrier.get("dyaw_rad", 0.0))
	if absf(dyaw) >= 1e-12:
		return sat_robot_vs_obb_raw(
			pose_in,
			is_round,
			radius_in,
			hl_in,
			hw_in,
			0.5 * (ax0 + ax1),
			0.5 * (ay0 + ay1),
			0.5 * (ax1 - ax0),
			0.5 * (ay1 - ay0),
			dyaw
		)
	if is_round:
		if pose_in.x + radius_in <= ax0 or pose_in.x - radius_in >= ax1 or pose_in.y + radius_in <= ay0 or pose_in.y - radius_in >= ay1:
			return Vector3.ZERO
		var qx := clampf(pose_in.x, ax0, ax1)
		var qy := clampf(pose_in.y, ay0, ay1)
		var dx := pose_in.x - qx
		var dy := pose_in.y - qy
		var d2 := dx * dx + dy * dy
		if d2 >= radius_in * radius_in:
			return Vector3.ZERO
		if d2 > 1e-12:
			var d := sqrt(d2)
			return Vector3(dx / d, dy / d, radius_in - d)
		var dl := pose_in.x - ax0
		var dr := ax1 - pose_in.x
		var db := pose_in.y - ay0
		var dt := ay1 - pose_in.y
		var m := minf(minf(dl, dr), minf(db, dt))
		if m == dl: return Vector3(-1.0, 0.0, radius_in + dl)
		if m == dr: return Vector3(1.0, 0.0, radius_in + dr)
		if m == db: return Vector3(0.0, -1.0, radius_in + db)
		return Vector3(0.0, 1.0, radius_in + dt)
	var r_bound := hl_in + hw_in
	if pose_in.x + r_bound <= ax0 or pose_in.x - r_bound >= ax1 or pose_in.y + r_bound <= ay0 or pose_in.y - r_bound >= ay1:
		return Vector3.ZERO
	return sat_robot_vs_obb_raw(
		pose_in,
		false,
		radius_in,
		hl_in,
		hw_in,
		0.5 * (ax0 + ax1),
		0.5 * (ay0 + ay1),
		0.5 * (ax1 - ax0),
		0.5 * (ay1 - ay0),
		0.0
	)


static func sat_robot_vs_obb(
	pose_in: Vector3,
	is_round: bool,
	radius_in: float,
	hl_in: float,
	hw_in: float,
	obs: Dictionary
) -> Vector3:
	var ocx := float(obs.get("cx_in", obs.get("cx", 0.0)))
	var ocy := float(obs.get("cy_in", obs.get("cy", 0.0)))
	var o_hl := 0.5 * float(obs.get("length_in", 8.55))
	var o_hw := 0.5 * float(obs.get("width_in", 8.2))
	var oyaw := float(obs.get("yaw_rad", obs.get("yaw", 0.0)))
	return sat_robot_vs_obb_raw(pose_in, is_round, radius_in, hl_in, hw_in, ocx, ocy, o_hl, o_hw, oyaw)


static func sat_robot_vs_obb_raw(
	pose_in: Vector3,
	is_round: bool,
	radius_in: float,
	hl_in: float,
	hw_in: float,
	ocx: float,
	ocy: float,
	o_hl: float,
	o_hw: float,
	oyaw: float
) -> Vector3:
	var dx_c := pose_in.x - ocx
	var dy_c := pose_in.y - ocy
	var r_sum := (radius_in if is_round else (hl_in + hw_in)) + (o_hl + o_hw)
	if dx_c * dx_c + dy_c * dy_c >= r_sum * r_sum:
		return Vector3.ZERO
	var oc_x := Vector2(cos(oyaw), sin(oyaw))
	var oc_y := Vector2(-oc_x.y, oc_x.x)
	var delta := Vector2(dx_c, dy_c)

	if is_round:
		var lx := delta.dot(oc_x)
		var ly := delta.dot(oc_y)
		var qx := clampf(lx, -o_hl, o_hl)
		var ly_c := clampf(ly, -o_hw, o_hw)
		var dx := lx - qx
		var dy := ly - ly_c
		var d2 := dx * dx + dy * dy
		if d2 >= radius_in * radius_in:
			return Vector3.ZERO
		if d2 > 1e-12:
			var d := sqrt(d2)
			var n_world := oc_x * (dx / d) + oc_y * (dy / d)
			return Vector3(n_world.x, n_world.y, radius_in - d)
		return Vector3(oc_x.x, oc_x.y, radius_in + minf(o_hl - absf(lx), o_hw - absf(ly)))

	var rc_x := Vector2(cos(pose_in.z), sin(pose_in.z))
	var rc_y := Vector2(-rc_x.y, rc_x.x)
	var min_overlap := INF
	var best_ax_x := 0.0
	var best_ax_y := 0.0

	# Unrolled 4-axis SAT test (zero Array allocation)
	var ov0 := (hl_in + o_hl * absf(rc_x.dot(oc_x)) + o_hw * absf(rc_x.dot(oc_y))) - absf(delta.dot(rc_x))
	if ov0 <= 0.0:
		return Vector3.ZERO
	min_overlap = ov0
	var s0 := 1.0 if delta.dot(rc_x) >= 0.0 else -1.0
	best_ax_x = rc_x.x * s0
	best_ax_y = rc_x.y * s0

	var ov1 := (hw_in + o_hl * absf(rc_y.dot(oc_x)) + o_hw * absf(rc_y.dot(oc_y))) - absf(delta.dot(rc_y))
	if ov1 <= 0.0:
		return Vector3.ZERO
	if ov1 < min_overlap:
		min_overlap = ov1
		var s1 := 1.0 if delta.dot(rc_y) >= 0.0 else -1.0
		best_ax_x = rc_y.x * s1
		best_ax_y = rc_y.y * s1

	var d_ox := delta.dot(oc_x)
	var ov2 := (hl_in * absf(oc_x.dot(rc_x)) + hw_in * absf(oc_x.dot(rc_y)) + o_hl) - absf(d_ox)
	if ov2 <= 0.0:
		return Vector3.ZERO
	if ov2 < min_overlap:
		min_overlap = ov2
		var s2 := 1.0 if d_ox >= 0.0 else -1.0
		best_ax_x = oc_x.x * s2
		best_ax_y = oc_x.y * s2

	var d_oy := delta.dot(oc_y)
	var ov3 := (hl_in * absf(oc_y.dot(rc_x)) + hw_in * absf(oc_y.dot(rc_y)) + o_hw) - absf(d_oy)
	if ov3 <= 0.0:
		return Vector3.ZERO
	if ov3 < min_overlap:
		min_overlap = ov3
		var s3 := 1.0 if d_oy >= 0.0 else -1.0
		best_ax_x = oc_y.x * s3
		best_ax_y = oc_y.y * s3

	return Vector3(best_ax_x, best_ax_y, min_overlap)


static func apply_world_sliding_impulse(
	mc: MissionController,
	nrm: Vector2,
	eff_mass: float,
	eff_inertia: float,
	mu_slide: float
) -> void:
	var c := cos(mc._sim_pose_in.z)
	var s := sin(mc._sim_pose_in.z)
	var vw := Vector2(mc._sim_vx_m_s * c - mc._sim_vy_m_s * s, mc._sim_vx_m_s * s + mc._sim_vy_m_s * c)
	var vn := vw.dot(nrm)
	if vn < 0.0:
		var tang := Vector2(-nrm.y, nrm.x)
		var vt := vw.dot(tang)
		var jn := -vn * eff_mass
		var jt := clampf(-vt * eff_mass * 0.5, -mu_slide * jn, mu_slide * jn)
		vw += (jn * nrm + jt * tang) / eff_mass
		mc._sim_vx_m_s = vw.x * c + vw.y * s
		mc._sim_vy_m_s = -vw.x * s + vw.y * c
		mc._sim_w_rad_s += (jt * 0.08) / eff_inertia


static func apply_plush_pair_impulse(
	mc: MissionController,
	nrm_p_to_r: Vector2,
	r_mass: float,
	r_inertia: float,
	po: Dictionary,
	p_mass: float,
	mu_p: float
) -> void:
	var c := cos(mc._sim_pose_in.z)
	var s := sin(mc._sim_pose_in.z)
	var vr := Vector2(mc._sim_vx_m_s * c - mc._sim_vy_m_s * s, mc._sim_vx_m_s * s + mc._sim_vy_m_s * c)
	var vp := Vector2(float(po.get("vx_m_s", 0.0)), float(po.get("vy_m_s", 0.0)))
	var v_rel := vr - vp
	var vn := v_rel.dot(nrm_p_to_r)
	if vn < 0.0:
		var inv_m := 1.0 / r_mass + 1.0 / p_mass
		var jn := -1.1 * vn / inv_m
		var tang := Vector2(-nrm_p_to_r.y, nrm_p_to_r.x)
		var vt := v_rel.dot(tang)
		var jt := clampf(-vt * 0.5 / inv_m, -mu_p * jn, mu_p * jn)
		var imp := jn * nrm_p_to_r + jt * tang
		vr += imp / r_mass
		vp -= imp / p_mass
		mc._sim_vx_m_s = vr.x * c + vr.y * s
		mc._sim_vy_m_s = -vr.x * s + vr.y * c
		po["vx_m_s"] = vp.x
		po["vy_m_s"] = vp.y
		var p_len_m := float(po.get("length_in", 5.0)) * RobotConfig.IN_TO_M
		var p_wid_m := float(po.get("width_in", 4.2)) * RobotConfig.IN_TO_M
		var p_inertia := maxf(1e-4, (1.0 / 12.0) * p_mass * (p_len_m * p_len_m + p_wid_m * p_wid_m))
		var r_arm := Vector2(float(po.get("cx_in", 0.0)) - mc._sim_pose_in.x, float(po.get("cy_in", 0.0)) - mc._sim_pose_in.y) * RobotConfig.IN_TO_M
		var torque_arm := r_arm.cross(-imp)
		po["w_rad_s"] = float(po.get("w_rad_s", 0.0)) + clampf(torque_arm / p_inertia, -8.0, 8.0)
		mc._sim_w_rad_s += clampf((r_arm.cross(imp)) / r_inertia * 0.25, -3.0, 3.0)


static func clamp_plush_against_barriers(po: Dictionary, barriers: Array) -> void:
	var pcx := float(po.get("cx_in", 0.0))
	var pcy := float(po.get("cy_in", 0.0))
	var yaw := float(po.get("yaw_rad", 0.0))
	var hl := 0.5 * float(po.get("length_in", 5.0))
	var hw := 0.5 * float(po.get("width_in", 4.2))
	for b in barriers:
		if not (b is Dictionary):
			continue
		var mtv := sat_robot_vs_aabb(Vector3(pcx, pcy, yaw), false, 0.0, hl, hw, b as Dictionary)
		if mtv.z > 0.0:
			pcx += mtv.x * mtv.z
			pcy += mtv.y * mtv.z
			var vn := float(po.get("vx_m_s", 0.0)) * mtv.x + float(po.get("vy_m_s", 0.0)) * mtv.y
			if vn < 0.0:
				po["vx_m_s"] = float(po.get("vx_m_s", 0.0)) - vn * mtv.x
				po["vy_m_s"] = float(po.get("vy_m_s", 0.0)) - vn * mtv.y
	po["cx_in"] = pcx
	po["cy_in"] = pcy
