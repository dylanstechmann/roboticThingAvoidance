class_name EkfEstimator
extends RefCounted

const DEFAULT_WHEEL_RADIUS_IN := 40.0 / 25.4
const DEFAULT_COUNTS_PER_REV := 1120
const GYRO_NOISE_RAD_S := 0.02
const LINE_NOISE_IN := 0.1
const SHALLOWEST_CROSSING := 0.15
const TOF_RANGE_NOISE_IN := 0.3
const TOF_GATE_SIGMA := 3.0
const STILLNESS_GATE_SIGMA := 4.0

var wheel_radius_in: float = DEFAULT_WHEEL_RADIUS_IN
var counts_per_rev: int = DEFAULT_COUNTS_PER_REV
var matching_mode: String = "ring"
var use_stillness: bool = true

var _x: Array[float] = [0.0, 0.0, 0.0, 0.0]
var _P: Array = []
var _before: Vector3 = Vector3.ZERO
var _after: Vector3 = Vector3.ZERO

var line_updates: int = 0
var line_skipped: int = 0
var bias_updates: int = 0
var range_updates: int = 0
var range_rejected: int = 0

var _err_sq: float = 0.0
var _err_n: int = 0
var _err_max_in: float = 0.0
var _head_err_max_rad: float = 0.0

var _cached_sig: Array = []
var _cached_aabbs: Array[Dictionary] = []
var _cached_poly_segs: Array[Dictionary] = []


func _init(pos_sd: float = 0.5, heading_sd: float = 0.03, bias_sd: float = 0.02) -> void:
	init_pose(Vector3.ZERO, pos_sd, heading_sd, bias_sd)


func configure_wheel(p_wheel_radius_in: float, p_counts_per_rev: int) -> void:
	if is_finite(p_wheel_radius_in) and p_wheel_radius_in > 0.0:
		wheel_radius_in = p_wheel_radius_in
	if p_counts_per_rev > 0:
		counts_per_rev = p_counts_per_rev


func init_pose(pose_in: Vector3, pos_sd: float = 0.5, heading_sd: float = 0.03, bias_sd: float = 0.02) -> void:
	var th := SensorSuite.wrap_angle(pose_in.z)
	_x = [
		pose_in.x if is_finite(pose_in.x) else 0.0,
		pose_in.y if is_finite(pose_in.y) else 0.0,
		th,
		0.0,
	]
	_P = _mat4_zero()
	_P[0][0] = pos_sd * pos_sd
	_P[1][1] = pos_sd * pos_sd
	_P[2][2] = heading_sd * heading_sd
	_P[3][3] = bias_sd * bias_sd
	_before = Vector3(_x[0], _x[1], _x[2])
	_after = _before
	line_updates = 0
	line_skipped = 0
	bias_updates = 0
	range_updates = 0
	range_rejected = 0
	_err_sq = 0.0
	_err_n = 0
	_err_max_in = 0.0
	_head_err_max_rad = 0.0


func get_pose_in() -> Vector3:
	return Vector3(_x[0], _x[1], _x[2])


func get_gyro_bias_rad_s() -> float:
	return _x[3]


func get_covariance_xy_trace() -> float:
	if _P.size() < 2:
		return 0.0
	var tr := float(_P[0][0]) + float(_P[1][1])
	return tr if is_finite(tr) else 0.0


func predict(encoder_delta: Vector2, gyro_rad_s: float, dt: float) -> void:
	if not is_finite(dt) or dt <= 0.0:
		return
	if not is_finite(encoder_delta.x) or not is_finite(encoder_delta.y) or not is_finite(gyro_rad_s):
		return

	var per_count := TAU * wheel_radius_in / float(maxi(1, counts_per_rev))
	var ds := 0.5 * (encoder_delta.x + encoder_delta.y) * per_count
	var px := _x[0]
	var py := _x[1]
	var pth := _x[2]
	var pb := _x[3]
	var dth := (gyro_rad_s - pb) * dt
	var mid := pth + 0.5 * dth

	var nx := px + ds * cos(mid)
	var ny := py + ds * sin(mid)
	var nth := SensorSuite.wrap_angle(pth + dth)

	_before = Vector3(px, py, pth)
	_x[0] = nx
	_x[1] = ny
	_x[2] = nth
	_after = Vector3(nx, ny, nth)

	var sin_mid := sin(mid)
	var cos_mid := cos(mid)
	var F := [
		[1.0, 0.0, -ds * sin_mid, 0.5 * ds * sin_mid * dt],
		[0.0, 1.0, ds * cos_mid, -0.5 * ds * cos_mid * dt],
		[0.0, 0.0, 1.0, -dt],
		[0.0, 0.0, 0.0, 1.0],
	]
	var q_s := pow(0.02 * absf(ds) + per_count, 2.0)
	var q_th := pow(0.02 * dt, 2.0) + pow(0.002 * absf(dth), 2.0)
	var q_b := 1e-8
	var FP := _mat4_mul(F, _P)
	var FPFt := _mat4_mul(FP, _mat4_transpose(F))
	FPFt[0][0] += q_s
	FPFt[1][1] += q_s
	FPFt[2][2] += q_th
	FPFt[3][3] += q_b
	_P = _symmetrize4(FPFt)


func inflate_contact_uncertainty(dt: float) -> void:
	if not is_finite(dt) or dt <= 0.0 or _P.size() < 4:
		return
	_P[0][0] = minf(16.0, float(_P[0][0]) + 6.0 * dt)
	_P[1][1] = minf(16.0, float(_P[1][1]) + 6.0 * dt)
	_P[2][2] = minf(0.25, float(_P[2][2]) + 0.15 * dt)


func update_stillness(
	gyro_rad_s: float,
	gyro_noise_rad_s: float = GYRO_NOISE_RAD_S,
	gate_sigma: float = STILLNESS_GATE_SIGMA
) -> bool:
	if not use_stillness or not is_finite(gyro_rad_s) or not is_finite(gyro_noise_rad_s) or gyro_noise_rad_s <= 0.0:
		return false
	var H: Array[float] = [0.0, 0.0, 0.0, 1.0]
	var innov := gyro_rad_s - _x[3]
	var ok := _scalar_update(H, innov, gyro_noise_rad_s * gyro_noise_rad_s, gate_sigma)
	if ok:
		bias_updates += 1
	return ok


func update_range_wall(
	ray_origin_local_in: Vector2,
	ray_angle_local: float,
	measured_in: float,
	barriers_in: Array,
	range_noise_in: float = TOF_RANGE_NOISE_IN,
	gate_sigma: float = TOF_GATE_SIGMA,
	max_range_in: float = SensorSuite.MAX_RANGE_IN
) -> bool:
	if not is_finite(measured_in) or measured_in < 0.0 or not is_finite(ray_angle_local):
		range_rejected += 1
		return false
	if not is_finite(ray_origin_local_in.x) or not is_finite(ray_origin_local_in.y):
		range_rejected += 1
		return false
	if not is_finite(range_noise_in) or range_noise_in <= 0.0:
		range_rejected += 1
		return false

	var th := _x[2]
	var c := cos(th)
	var s := sin(th)
	var p_ray := Vector2(
		_x[0] + ray_origin_local_in.x * c - ray_origin_local_in.y * s,
		_x[1] + ray_origin_local_in.x * s + ray_origin_local_in.y * c
	)
	var ray_ang := th + ray_angle_local
	var hit := _ray_cast_barriers_cached(p_ray, ray_ang, barriers_in, max_range_in)
	var h0 := float(hit.get("hit_dist", -1.0))
	if h0 < 0.0:
		range_rejected += 1
		return false

	var n: Vector2 = hit["normal"]
	var u := Vector2(cos(ray_ang), sin(ray_ang))
	var denom := n.dot(u)
	if absf(denom) < 1e-9 or denom >= 0.0:
		range_rejected += 1
		return false

	# Reject corner-grazing discontinuities (e.g., ray skimming an exterior divider corner where
	# a tiny perturbation jumps across the corner and can destabilize the EKF).
	var p_hit := p_ray + h0 * u
	var seg_a: Vector2 = hit["seg_a"]
	var seg_b: Vector2 = hit["seg_b"]
	if minf(p_hit.distance_to(seg_a), p_hit.distance_to(seg_b)) <= 0.011:
		var hit_bi := int(hit.get("barrier_idx", -1))
		if not _point_covered_by_other_aabb(p_hit, hit_bi):
			range_rejected += 1
			return false

	var p_perp := Vector2(
		-ray_origin_local_in.y * c - ray_origin_local_in.x * s,
		-ray_origin_local_in.y * s + ray_origin_local_in.x * c
	)
	var u_perp := Vector2(-u.y, u.x)
	var H: Array[float] = [
		-n.x / denom,
		-n.y / denom,
		(-n.dot(p_perp) - h0 * n.dot(u_perp)) / denom,
		0.0,
	]

	if absf(H[0]) > 25.0 or absf(H[1]) > 25.0 or absf(H[2]) > 400.0:
		range_rejected += 1
		return false

	var ok := _scalar_update(H, measured_in - h0, range_noise_in * range_noise_in, gate_sigma)
	if ok:
		range_updates += 1
	else:
		range_rejected += 1
	return ok


func _barriers_match_cache(barriers_in: Array) -> bool:
	if barriers_in.size() != _cached_sig.size():
		return false
	for i in range(barriers_in.size()):
		var b: Variant = barriers_in[i]
		var sig: Variant = _cached_sig[i]
		if b is Dictionary and sig is Array and (sig as Array).size() == 5:
			var bd := b as Dictionary
			var sa := sig as Array
			if float(bd.get("x0", 0.0)) != float(sa[0]) or float(bd.get("y0", 0.0)) != float(sa[1]) or float(bd.get("x1", 0.0)) != float(sa[2]) or float(bd.get("y1", 0.0)) != float(sa[3]) or float(bd.get("dyaw_rad", 0.0)) != float(sa[4]):
				return false
		elif b is PackedVector2Array and sig is PackedVector2Array:
			if (b as PackedVector2Array) != (sig as PackedVector2Array):
				return false
		else:
			return false
	return true


func _ensure_barrier_cache(barriers_in: Array) -> bool:
	if barriers_in.is_empty():
		_cached_sig.clear()
		_cached_aabbs.clear()
		_cached_poly_segs.clear()
		return false
	if _barriers_match_cache(barriers_in):
		return not (_cached_aabbs.is_empty() and _cached_poly_segs.is_empty())

	_cached_sig.clear()
	_cached_aabbs.clear()
	_cached_poly_segs.clear()
	for idx in range(barriers_in.size()):
		var b: Variant = barriers_in[idx]
		if b is Dictionary:
			var bd := b as Dictionary
			var x0 := float(bd.get("x0", 0.0))
			var y0 := float(bd.get("y0", 0.0))
			var x1 := float(bd.get("x1", 0.0))
			var y1 := float(bd.get("y1", 0.0))
			var dyaw := float(bd.get("dyaw_rad", 0.0))
			_cached_sig.append([x0, y0, x1, y1, dyaw])
			var ax0 := minf(x0, x1)
			var ax1 := maxf(x0, x1)
			var ay0 := minf(y0, y1)
			var ay1 := maxf(y0, y1)
			if absf(dyaw) < 1e-12:
				_cached_aabbs.append({
					"idx": idx,
					"x0": ax0,
					"y0": ay0,
					"x1": ax1,
					"y1": ay1,
				})
			else:
				var cx := 0.5 * (ax0 + ax1)
				var cy := 0.5 * (ay0 + ay1)
				var hl := 0.5 * (ax1 - ax0)
				var hw := 0.5 * (ay1 - ay0)
				var c := cos(dyaw)
				var s := sin(dyaw)
				var corners := [
					Vector2(cx + c * hl - s * hw, cy + s * hl + c * hw),
					Vector2(cx - c * hl - s * hw, cy - s * hl + c * hw),
					Vector2(cx - c * hl + s * hw, cy - s * hl - c * hw),
					Vector2(cx + c * hl + s * hw, cy + s * hl - c * hw),
				]
				_append_poly_segments(corners, idx)
		elif b is PackedVector2Array:
			var pv := b as PackedVector2Array
			_cached_sig.append(pv.duplicate())
			var corners_arr: Array = []
			for pt in pv:
				corners_arr.append(pt)
			_append_poly_segments(corners_arr, idx)
		else:
			_cached_sig.append(null)
	return not (_cached_aabbs.is_empty() and _cached_poly_segs.is_empty())


func _append_poly_segments(pts: Array, barrier_idx: int) -> void:
	var n := pts.size()
	if n < 2:
		return
	for i in range(n):
		var a: Vector2 = pts[i]
		var b: Vector2 = pts[(i + 1) % n]
		var edge := b - a
		var elen := edge.length()
		if elen <= 1e-12:
			continue
		var nrm := Vector2(edge.y / elen, -edge.x / elen)
		_cached_poly_segs.append({
			"idx": barrier_idx,
			"a": a,
			"b": b,
			"n": nrm,
		})


func _point_covered_by_other_aabb(pt: Vector2, exclude_idx: int) -> bool:
	for box in _cached_aabbs:
		if int(box["idx"]) == exclude_idx:
			continue
		if pt.x >= float(box["x0"]) - 1e-4 and pt.x <= float(box["x1"]) + 1e-4 and pt.y >= float(box["y0"]) - 1e-4 and pt.y <= float(box["y1"]) + 1e-4:
			return true
	return false


func _ray_cast_barriers_cached(
	origin: Vector2,
	angle_rad: float,
	barriers_in: Array,
	max_range_in: float
) -> Dictionary:
	if not is_finite(origin.x) or not is_finite(origin.y) or not is_finite(angle_rad):
		return {"hit_dist": -1.0}
	if not _ensure_barrier_cache(barriers_in):
		return {"hit_dist": -1.0}

	var u := Vector2(cos(angle_rad), sin(angle_rad))
	var best_t := INF
	var best_a := Vector2.ZERO
	var best_b := Vector2.ZERO
	var best_n := Vector2.ZERO
	var best_idx := -1

	for box in _cached_aabbs:
		var ax0 := float(box["x0"])
		var ay0 := float(box["y0"])
		var ax1 := float(box["x1"])
		var ay1 := float(box["y1"])

		var tx_min := -INF
		var tx_max := INF
		var nx_enter := 0.0
		var nx_exit := 0.0
		if absf(u.x) < 1e-12:
			if origin.x < ax0 or origin.x > ax1:
				continue
		else:
			var inv_x := 1.0 / u.x
			var t1 := (ax0 - origin.x) * inv_x
			var t2 := (ax1 - origin.x) * inv_x
			if t1 <= t2:
				tx_min = t1
				tx_max = t2
				nx_enter = -1.0
				nx_exit = 1.0
			else:
				tx_min = t2
				tx_max = t1
				nx_enter = 1.0
				nx_exit = -1.0

		var ty_min := -INF
		var ty_max := INF
		var ny_enter := 0.0
		var ny_exit := 0.0
		if absf(u.y) < 1e-12:
			if origin.y < ay0 or origin.y > ay1:
				continue
		else:
			var inv_y := 1.0 / u.y
			var t1y := (ay0 - origin.y) * inv_y
			var t2y := (ay1 - origin.y) * inv_y
			if t1y <= t2y:
				ty_min = t1y
				ty_max = t2y
				ny_enter = -1.0
				ny_exit = 1.0
			else:
				ty_min = t2y
				ty_max = t1y
				ny_enter = 1.0
				ny_exit = -1.0

		var t_enter := maxf(tx_min, ty_min)
		var t_exit := minf(tx_max, ty_max)
		if t_exit < 0.0 or t_enter > t_exit:
			continue

		var t_hit := t_enter if t_enter >= 0.0 else t_exit
		if t_hit < 0.0 or t_hit > max_range_in or t_hit >= best_t:
			continue

		best_t = t_hit
		best_idx = int(box["idx"])
		if t_enter >= 0.0:
			if tx_min >= ty_min:
				var xf := ax0 if nx_enter < 0.0 else ax1
				best_a = Vector2(xf, ay0)
				best_b = Vector2(xf, ay1)
				best_n = Vector2(nx_enter, 0.0)
			else:
				var yf := ay0 if ny_enter < 0.0 else ay1
				best_a = Vector2(ax0, yf)
				best_b = Vector2(ax1, yf)
				best_n = Vector2(0.0, ny_enter)
		else:
			if tx_max <= ty_max:
				var xf_ex := ax1 if nx_exit > 0.0 else ax0
				best_a = Vector2(xf_ex, ay0)
				best_b = Vector2(xf_ex, ay1)
				best_n = Vector2(-nx_exit, 0.0)
			else:
				var yf_ex := ay1 if ny_exit > 0.0 else ay0
				best_a = Vector2(ax0, yf_ex)
				best_b = Vector2(ax1, yf_ex)
				best_n = Vector2(0.0, -ny_exit)

	for seg in _cached_poly_segs:
		var a: Vector2 = seg["a"]
		var b: Vector2 = seg["b"]
		var ex := b.x - a.x
		var ey := b.y - a.y
		var den := u.x * ey - u.y * ex
		if absf(den) < 1e-12:
			continue
		var t := ((a.x - origin.x) * ey - (a.y - origin.y) * ex) / den
		var u_seg := ((a.x - origin.x) * u.y - (a.y - origin.y) * u.x) / den
		if t >= 0.0 and u_seg >= 0.0 and u_seg <= 1.0 and t <= max_range_in and t < best_t:
			var nrm: Vector2 = seg["n"]
			if nrm.dot(u) > 0.0:
				nrm = -nrm
			best_t = t
			best_a = a
			best_b = b
			best_n = nrm
			best_idx = int(seg["idx"])

	if is_inf(best_t):
		return {"hit_dist": -1.0}
	return {
		"hit_dist": best_t,
		"seg_a": best_a,
		"seg_b": best_b,
		"normal": best_n,
		"barrier_idx": best_idx,
	}


func update_line_crossing(
	sensor_offset_local_in: Vector2,
	turned_white: bool,
	outer_ring: PackedVector2Array,
	inner_ring: PackedVector2Array
) -> bool:
	if outer_ring.size() < 3 or inner_ring.size() < 3:
		return false

	if matching_mode == "nearest":
		var h_fn := func(s: Array[float]) -> float:
			var pt := SensorSuite.to_world(Vector3(s[0], s[1], s[2]), sensor_offset_local_in)
			return minf(SensorSuite.ring_distance(pt, outer_ring), SensorSuite.ring_distance(pt, inner_ring))
		var ok_near := _numeric_scalar_update(h_fn, 0.0, 0.15 * 0.15, 3.0)
		if ok_near:
			line_updates += 1
		return ok_near

	var start := SensorSuite.to_world(_before, sensor_offset_local_in)
	var end := SensorSuite.to_world(_after, sensor_offset_local_in)
	var mx := end.x - start.x
	var my := end.y - start.y
	var length := sqrt(mx * mx + my * my)
	if length < 1e-6:
		line_skipped += 1
		return false
	var out_n := SensorSuite.outward_normal(end, outer_ring)
	var along := (mx * out_n.x + my * out_n.y) / length
	if absf(along) < SHALLOWEST_CROSSING:
		line_skipped += 1
		return false

	var ring := inner_ring if ((along > 0.0) == turned_white) else outer_ring
	var bx := -0.5 * mx
	var by := -0.5 * my
	var r_var := LINE_NOISE_IN * LINE_NOISE_IN + (length * length) / 12.0

	var h_ring := func(s: Array[float]) -> float:
		var pt := SensorSuite.to_world(Vector3(s[0], s[1], s[2]), sensor_offset_local_in)
		return SensorSuite.ring_distance(Vector2(pt.x + bx, pt.y + by), ring)

	var ok := _numeric_scalar_update(h_ring, 0.0, r_var, 3.0)
	if ok:
		line_updates += 1
	return ok


func get_errors(true_pose_in: Vector3, record_sample: bool = true) -> Dictionary:
	var pos_err := Vector2(_x[0] - true_pose_in.x, _x[1] - true_pose_in.y).length()
	var head_err_rad := absf(SensorSuite.wrap_angle(_x[2] - true_pose_in.z))
	if record_sample and is_finite(pos_err) and is_finite(head_err_rad):
		_err_sq += pos_err * pos_err
		_err_n += 1
		_err_max_in = maxf(_err_max_in, pos_err)
		_head_err_max_rad = maxf(_head_err_max_rad, head_err_rad)

	var rms := sqrt(_err_sq / float(_err_n)) if _err_n > 0 else pos_err
	return {
		"position_error_in": snappedf(pos_err, 0.0001),
		"rms_position_error_in": snappedf(rms, 0.0001),
		"max_position_error_in": snappedf(_err_max_in if _err_n > 0 else pos_err, 0.0001),
		"heading_error_rad": head_err_rad,
		"heading_error_deg": snappedf(rad_to_deg(head_err_rad), 0.01),
		"max_heading_error_deg": snappedf(rad_to_deg(_head_err_max_rad if _err_n > 0 else head_err_rad), 0.01),
		"gyro_bias_rad_s": _x[3],
		"line_updates": line_updates,
		"line_skipped": line_skipped,
		"bias_updates": bias_updates,
		"range_updates": range_updates,
		"range_rejected": range_rejected,
	}


func _numeric_scalar_update(h_fn: Callable, z: float, r_var: float, gate_sigma: float) -> bool:
	var h0: Variant = h_fn.call(_x)
	if h0 == null or not is_finite(float(h0)):
		return false
	var h0_f := float(h0)
	var eps: Array[float] = [0.01, 0.01, 0.001, 0.001]
	var H: Array[float] = [0.0, 0.0, 0.0, 0.0]
	for i in range(4):
		var xp: Array[float] = [_x[0], _x[1], _x[2], _x[3]]
		xp[i] += eps[i]
		var hp: Variant = h_fn.call(xp)
		if hp == null or not is_finite(float(hp)):
			return false
		H[i] = (float(hp) - h0_f) / eps[i]
	return _scalar_update(H, z - h0_f, r_var, gate_sigma)


func _scalar_update(H: Array[float], innov: float, r_var: float, gate_sigma: float) -> bool:
	if not is_finite(innov) or not is_finite(r_var) or r_var <= 0.0:
		return false
	var PHt: Array[float] = [0.0, 0.0, 0.0, 0.0]
	for i in range(4):
		var acc := 0.0
		for j in range(4):
			acc += float(_P[i][j]) * H[j]
		PHt[i] = acc
	var S := r_var
	for i in range(4):
		S += H[i] * PHt[i]
	if not is_finite(S) or S <= 1e-12:
		return false
	if innov * innov > gate_sigma * gate_sigma * S:
		return false

	var K: Array[float] = [0.0, 0.0, 0.0, 0.0]
	for i in range(4):
		K[i] = PHt[i] / S
		_x[i] += K[i] * innov
	_x[2] = SensorSuite.wrap_angle(_x[2])

	# Joseph stabilized covariance update: P = (I - K*H) * P * (I - K*H)^T + K * r_var * K^T
	var I_KH := _mat4_identity()
	for i in range(4):
		for j in range(4):
			I_KH[i][j] -= K[i] * H[j]
	var P_new := _mat4_mul(_mat4_mul(I_KH, _P), _mat4_transpose(I_KH))
	for i in range(4):
		for j in range(4):
			P_new[i][j] += K[i] * r_var * K[j]
	_P = _symmetrize4(P_new)
	return true


static func _mat4_zero() -> Array:
	return [
		[0.0, 0.0, 0.0, 0.0],
		[0.0, 0.0, 0.0, 0.0],
		[0.0, 0.0, 0.0, 0.0],
		[0.0, 0.0, 0.0, 0.0],
	]


static func _mat4_identity() -> Array:
	return [
		[1.0, 0.0, 0.0, 0.0],
		[0.0, 1.0, 0.0, 0.0],
		[0.0, 0.0, 1.0, 0.0],
		[0.0, 0.0, 0.0, 1.0],
	]


static func _mat4_transpose(a: Array) -> Array:
	var out := _mat4_zero()
	for i in range(4):
		for j in range(4):
			out[i][j] = float(a[j][i])
	return out


static func _mat4_mul(a: Array, b: Array) -> Array:
	var out := _mat4_zero()
	for i in range(4):
		for j in range(4):
			var acc := 0.0
			for k in range(4):
				acc += float(a[i][k]) * float(b[k][j])
			out[i][j] = acc
	return out


static func _symmetrize4(a: Array) -> Array:
	var out := _mat4_zero()
	for i in range(4):
		for j in range(4):
			out[i][j] = 0.5 * (float(a[i][j]) + float(a[j][i]))
	return out
