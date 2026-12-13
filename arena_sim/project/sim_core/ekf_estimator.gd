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
var _cached_barriers_ref: Array = []
var _cached_barriers_ver: int = -1
var _cached_aabb_count: int = 0
var _cached_aabb_slab: PackedFloat64Array = PackedFloat64Array()
var _cached_aabb_idx: PackedInt32Array = PackedInt32Array()
var _cached_seg_count: int = 0
var _cached_seg_slab: PackedFloat64Array = PackedFloat64Array()
var _cached_seg_idx: PackedInt32Array = PackedInt32Array()
var _last_hit_dist: float = -1.0
var _last_hit_ax: float = 0.0
var _last_hit_ay: float = 0.0
var _last_hit_bx: float = 0.0
var _last_hit_by: float = 0.0
var _last_hit_nx: float = 0.0
var _last_hit_ny: float = 0.0
var _last_hit_idx: int = -1


func _init(pos_sd: float = 0.5, heading_sd: float = 0.03, bias_sd: float = 0.02) -> void:
	_P = _mat4_zero()
	init_pose(Vector3.ZERO, pos_sd, heading_sd, bias_sd)


func configure_wheel(p_wheel_radius_in: float, p_counts_per_rev: int) -> void:
	if is_finite(p_wheel_radius_in) and p_wheel_radius_in > 0.0:
		wheel_radius_in = p_wheel_radius_in
	if p_counts_per_rev > 0:
		counts_per_rev = p_counts_per_rev


func _ensure_p_matrix() -> void:
	if _P.size() != 4:
		_P = _mat4_zero()
		return
	for i in range(4):
		if not (_P[i] is Array) or (_P[i] as Array).size() != 4:
			_P = _mat4_zero()
			return


func init_pose(pose_in: Vector3, pos_sd: float = 0.5, heading_sd: float = 0.03, bias_sd: float = 0.02) -> void:
	var th := SensorSuite.wrap_angle(pose_in.z)
	_x[0] = pose_in.x if is_finite(pose_in.x) else 0.0
	_x[1] = pose_in.y if is_finite(pose_in.y) else 0.0
	_x[2] = th
	_x[3] = 0.0
	_ensure_p_matrix()
	var r0: Array = _P[0]
	var r1: Array = _P[1]
	var r2: Array = _P[2]
	var r3: Array = _P[3]
	r0[0] = pos_sd * pos_sd
	r0[1] = 0.0
	r0[2] = 0.0
	r0[3] = 0.0
	r1[0] = 0.0
	r1[1] = pos_sd * pos_sd
	r1[2] = 0.0
	r1[3] = 0.0
	r2[0] = 0.0
	r2[1] = 0.0
	r2[2] = heading_sd * heading_sd
	r2[3] = 0.0
	r3[0] = 0.0
	r3[1] = 0.0
	r3[2] = 0.0
	r3[3] = bias_sd * bias_sd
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
	var f02 := -ds * sin_mid
	var f03 := 0.5 * ds * sin_mid * dt
	var f12 := ds * cos_mid
	var f13 := -0.5 * ds * cos_mid * dt
	var f23 := -dt

	var qs_base := 0.02 * absf(ds) + per_count
	var q_s := qs_base * qs_base
	var qth_a := 0.02 * dt
	var qth_b := 0.002 * absf(dth)
	var q_th := qth_a * qth_a + qth_b * qth_b
	var q_b := 1e-8

	_ensure_p_matrix()
	var r0: Array = _P[0]
	var r1: Array = _P[1]
	var r2: Array = _P[2]
	var r3: Array = _P[3]
	var p00 := float(r0[0])
	var p01 := float(r0[1])
	var p02 := float(r0[2])
	var p03 := float(r0[3])
	var p10 := float(r1[0])
	var p11 := float(r1[1])
	var p12 := float(r1[2])
	var p13 := float(r1[3])
	var p20 := float(r2[0])
	var p21 := float(r2[1])
	var p22 := float(r2[2])
	var p23 := float(r2[3])
	var p30 := float(r3[0])
	var p31 := float(r3[1])
	var p32 := float(r3[2])
	var p33 := float(r3[3])

	# Unrolled FP = F * P (zero heap allocations)
	var fp00 := p00 + f02 * p20 + f03 * p30
	var fp01 := p01 + f02 * p21 + f03 * p31
	var fp02 := p02 + f02 * p22 + f03 * p32
	var fp03 := p03 + f02 * p23 + f03 * p33

	var fp10 := p10 + f12 * p20 + f13 * p30
	var fp11 := p11 + f12 * p21 + f13 * p31
	var fp12 := p12 + f12 * p22 + f13 * p32
	var fp13 := p13 + f12 * p23 + f13 * p33

	var fp20 := p20 + f23 * p30
	var fp21 := p21 + f23 * p31
	var fp22 := p22 + f23 * p32
	var fp23 := p23 + f23 * p33

	# Unrolled Q = FP * F^T + Q_proc
	var q00 := fp00 + fp02 * f02 + fp03 * f03 + q_s
	var q01 := fp01 + fp02 * f12 + fp03 * f13
	var q02 := fp02 + fp03 * f23
	var q03 := fp03

	var q10 := fp10 + fp12 * f02 + fp13 * f03
	var q11 := fp11 + fp12 * f12 + fp13 * f13 + q_s
	var q12 := fp12 + fp13 * f23
	var q13 := fp13

	var q20 := fp20 + fp22 * f02 + fp23 * f03
	var q21 := fp21 + fp22 * f12 + fp23 * f13
	var q22 := fp22 + fp23 * f23 + q_th
	var q23 := fp23

	var q30 := p30 + p32 * f02 + p33 * f03
	var q31 := p31 + p32 * f12 + p33 * f13
	var q32 := p32 + p33 * f23
	var q33 := p33 + q_b

	# Symmetrize in-place
	var s01 := 0.5 * (q01 + q10)
	var s02 := 0.5 * (q02 + q20)
	var s03 := 0.5 * (q03 + q30)
	var s12 := 0.5 * (q12 + q21)
	var s13 := 0.5 * (q13 + q31)
	var s23 := 0.5 * (q23 + q32)
	r0[0] = q00; r0[1] = s01; r0[2] = s02; r0[3] = s03
	r1[0] = s01; r1[1] = q11; r1[2] = s12; r1[3] = s13
	r2[0] = s02; r2[1] = s12; r2[2] = q22; r2[3] = s23
	r3[0] = s03; r3[1] = s13; r3[2] = s23; r3[3] = q33


func inflate_contact_uncertainty(dt: float) -> void:
	if not is_finite(dt) or dt <= 0.0 or _P.size() < 4:
		return
	var p0 := float(_P[0][0])
	var p1 := float(_P[1][1])
	var p2 := float(_P[2][2])
	var d0 := maxf(0.0, minf(12.0, p0 + 6.0 * dt) - p0)
	var d1 := maxf(0.0, minf(12.0, p1 + 6.0 * dt) - p1)
	var d2 := maxf(0.0, minf(0.03, p2 + 0.02 * dt) - p2)
	_P[0][0] = p0 + d0
	_P[1][1] = p1 + d1
	_P[2][2] = p2 + d2


func update_stillness(
	gyro_rad_s: float,
	gyro_noise_rad_s: float = GYRO_NOISE_RAD_S,
	gate_sigma: float = STILLNESS_GATE_SIGMA
) -> bool:
	if not use_stillness or not is_finite(gyro_rad_s) or not is_finite(gyro_noise_rad_s) or gyro_noise_rad_s <= 0.0:
		return false
	var innov := gyro_rad_s - _x[3]
	var ok := _scalar_update_4(0.0, 0.0, 0.0, 1.0, innov, gyro_noise_rad_s * gyro_noise_rad_s, gate_sigma)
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
	max_range_in: float = SensorSuite.MAX_RANGE_IN,
	fov_cone_deg: float = 0.0,
	subray_count: int = 1,
	max_h2_jac: float = 400.0,
	suppress_heading_update: bool = false,
	barriers_ver: int = -1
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
	var eff_noise := range_noise_in
	var h0 := -1.0
	var nx := 0.0
	var ny := 0.0
	var sax := 0.0
	var say := 0.0
	var sbx := 0.0
	var sby := 0.0
	var hit_bi := -1
	if is_finite(fov_cone_deg) and fov_cone_deg > 0.0 and subray_count > 1:
		var half_cone := deg_to_rad(0.5 * fov_cone_deg)
		var best_d := INF
		var best_ang := ray_ang
		for si in range(subray_count):
			var frac := -1.0 + 2.0 * float(si) / float(subray_count - 1)
			var sa := ray_ang + frac * half_cone
			var sd := _ray_cast_barriers_fast(p_ray, sa, barriers_in, max_range_in, barriers_ver)
			if sd >= 0.0 and sd < best_d:
				best_d = sd
				best_ang = sa
				nx = _last_hit_nx
				ny = _last_hit_ny
				sax = _last_hit_ax
				say = _last_hit_ay
				sbx = _last_hit_bx
				sby = _last_hit_by
				hit_bi = _last_hit_idx
		if not is_inf(best_d):
			h0 = best_d
		ray_ang = best_ang
		# Account for 20 deg cone beamwidth discretization uncertainty
		eff_noise = sqrt(range_noise_in * range_noise_in + 0.35 * 0.35)
	else:
		h0 = _ray_cast_barriers_fast(p_ray, ray_ang, barriers_in, max_range_in, barriers_ver)
		nx = _last_hit_nx
		ny = _last_hit_ny
		sax = _last_hit_ax
		say = _last_hit_ay
		sbx = _last_hit_bx
		sby = _last_hit_by
		hit_bi = _last_hit_idx
	if h0 < 0.0:
		range_rejected += 1
		return false

	var n := Vector2(nx, ny)
	var u := Vector2(cos(ray_ang), sin(ray_ang))
	var denom := n.dot(u)
	if absf(denom) < 1e-9 or denom >= 0.0:
		range_rejected += 1
		return false

	# Reject corner-grazing discontinuities (e.g., ray skimming an exterior divider corner where
	# a tiny perturbation jumps across the corner and can destabilize the EKF).
	var p_hit := p_ray + h0 * u
	var seg_a := Vector2(sax, say)
	var seg_b := Vector2(sbx, sby)
	if minf(p_hit.distance_to(seg_a), p_hit.distance_to(seg_b)) <= 0.011:
		if not _point_covered_by_other_aabb_xy(p_hit.x, p_hit.y, hit_bi):
			range_rejected += 1
			return false

	var p_perp := Vector2(
		-ray_origin_local_in.y * c - ray_origin_local_in.x * s,
		-ray_origin_local_in.y * s + ray_origin_local_in.x * c
	)
	var h0_jac := -n.x / denom
	var h1_jac := -n.y / denom
	var h2_jac := (-n.dot(p_perp) - h0 * n.dot(Vector2(-u.y, u.x))) / denom

	# The gate honors sub-1.0 thresholds for the I2C cone path in mission_controller.update_range_wall
	# (passes 0.4); non-positive means the default 400; positive values are clamped to 0.05..400.
	if absf(h0_jac) > 25.0 or absf(h1_jac) > 25.0 or absf(h2_jac) > (400.0 if max_h2_jac <= 0.0 else clampf(max_h2_jac, 0.05, 400.0)):
		range_rejected += 1
		return false

	var h2_eff := 0.0 if suppress_heading_update else h2_jac
	var ok := _scalar_update_4(h0_jac, h1_jac, h2_eff, 0.0, measured_in - h0, eff_noise * eff_noise, gate_sigma)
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


func _ensure_barrier_cache(barriers_in: Array, barriers_ver: int = -1) -> bool:
	if barriers_in.is_empty():
		_cached_sig.clear()
		_cached_barriers_ref = []
		_cached_barriers_ver = -1
		_cached_aabb_count = 0
		_cached_aabb_slab.clear()
		_cached_aabb_idx.clear()
		_cached_seg_count = 0
		_cached_seg_slab.clear()
		_cached_seg_idx.clear()
		return false
	if barriers_ver >= 0 and barriers_ver == _cached_barriers_ver and is_same(barriers_in, _cached_barriers_ref) and barriers_in.size() == _cached_sig.size():
		return (_cached_aabb_count > 0 or _cached_seg_count > 0)
	if _barriers_match_cache(barriers_in):
		_cached_barriers_ref = barriers_in
		_cached_barriers_ver = barriers_ver
		return (_cached_aabb_count > 0 or _cached_seg_count > 0)

	_cached_sig.clear()
	_cached_barriers_ref = barriers_in
	_cached_barriers_ver = barriers_ver
	_cached_aabb_count = 0
	_cached_aabb_slab.clear()
	_cached_aabb_idx.clear()
	_cached_seg_count = 0
	_cached_seg_slab.clear()
	_cached_seg_idx.clear()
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
				_cached_aabb_slab.append(ax0)
				_cached_aabb_slab.append(ay0)
				_cached_aabb_slab.append(ax1)
				_cached_aabb_slab.append(ay1)
				_cached_aabb_idx.append(idx)
				_cached_aabb_count += 1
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
	return (_cached_aabb_count > 0 or _cached_seg_count > 0)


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
		var nx := edge.y / elen
		var ny := -edge.x / elen
		_cached_seg_slab.append(a.x)
		_cached_seg_slab.append(a.y)
		_cached_seg_slab.append(b.x)
		_cached_seg_slab.append(b.y)
		_cached_seg_slab.append(nx)
		_cached_seg_slab.append(ny)
		_cached_seg_idx.append(barrier_idx)
		_cached_seg_count += 1


func _point_covered_by_other_aabb(pt: Vector2, exclude_idx: int) -> bool:
	return _point_covered_by_other_aabb_xy(pt.x, pt.y, exclude_idx)


func _point_covered_by_other_aabb_xy(px: float, py: float, exclude_idx: int) -> bool:
	for i in range(_cached_aabb_count):
		if _cached_aabb_idx[i] == exclude_idx:
			continue
		var base := i * 4
		if (
			px >= _cached_aabb_slab[base] - 1e-4
			and px <= _cached_aabb_slab[base + 2] + 1e-4
			and py >= _cached_aabb_slab[base + 1] - 1e-4
			and py <= _cached_aabb_slab[base + 3] + 1e-4
		):
			return true
	return false


func _ray_cast_barriers_fast(
	origin: Vector2,
	angle_rad: float,
	barriers_in: Array,
	max_range_in: float,
	barriers_ver: int = -1
) -> float:
	if not is_finite(origin.x) or not is_finite(origin.y) or not is_finite(angle_rad):
		_last_hit_dist = -1.0
		return -1.0
	if not _ensure_barrier_cache(barriers_in, barriers_ver):
		_last_hit_dist = -1.0
		return -1.0

	var ox := origin.x
	var oy := origin.y
	var u := Vector2(cos(angle_rad), sin(angle_rad))
	var ux := u.x
	var uy := u.y
	var best_t := INF
	var best_ax := 0.0
	var best_ay := 0.0
	var best_bx := 0.0
	var best_by := 0.0
	var best_nx := 0.0
	var best_ny := 0.0
	var best_idx := -1
	var ux_small := absf(ux) < 1e-12
	var uy_small := absf(uy) < 1e-12
	var inv_x := 0.0 if ux_small else (1.0 / ux)
	var inv_y := 0.0 if uy_small else (1.0 / uy)
	var aabb_slab := _cached_aabb_slab

	for i in range(_cached_aabb_count):
		var base := i * 4
		var ax0 := aabb_slab[base]
		var ay0 := aabb_slab[base + 1]
		var ax1 := aabb_slab[base + 2]
		var ay1 := aabb_slab[base + 3]

		var tx_min := -INF
		var tx_max := INF
		var nx_enter := 0.0
		var nx_exit := 0.0
		if ux_small:
			if ox < ax0 or ox > ax1:
				continue
		else:
			var t1 := (ax0 - ox) * inv_x
			var t2 := (ax1 - ox) * inv_x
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
		if uy_small:
			if oy < ay0 or oy > ay1:
				continue
		else:
			var t1y := (ay0 - oy) * inv_y
			var t2y := (ay1 - oy) * inv_y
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

		var t_enter := tx_min if tx_min > ty_min else ty_min
		var t_exit := tx_max if tx_max < ty_max else ty_max
		if t_exit < 0.0 or t_enter > t_exit:
			continue

		var t_hit := t_enter if t_enter >= 0.0 else t_exit
		if t_hit < 0.0 or t_hit > max_range_in or t_hit >= best_t:
			continue

		best_t = t_hit
		best_idx = _cached_aabb_idx[i]
		if t_enter >= 0.0:
			if tx_min >= ty_min:
				var xf := ax0 if nx_enter < 0.0 else ax1
				best_ax = xf; best_ay = ay0; best_bx = xf; best_by = ay1
				best_nx = nx_enter; best_ny = 0.0
			else:
				var yf := ay0 if ny_enter < 0.0 else ay1
				best_ax = ax0; best_ay = yf; best_bx = ax1; best_by = yf
				best_nx = 0.0; best_ny = ny_enter
		else:
			if tx_max <= ty_max:
				var xf_ex := ax1 if nx_exit > 0.0 else ax0
				best_ax = xf_ex; best_ay = ay0; best_bx = xf_ex; best_by = ay1
				best_nx = -nx_exit; best_ny = 0.0
			else:
				var yf_ex := ay1 if ny_exit > 0.0 else ay0
				best_ax = ax0; best_ay = yf_ex; best_bx = ax1; best_by = yf_ex
				best_nx = 0.0; best_ny = -ny_exit

	var seg_slab := _cached_seg_slab
	for j in range(_cached_seg_count):
		var sbase := j * 6
		var ax := seg_slab[sbase]
		var ay := seg_slab[sbase + 1]
		var bx := seg_slab[sbase + 2]
		var by := seg_slab[sbase + 3]
		var ex := bx - ax
		var ey := by - ay
		var den := ux * ey - uy * ex
		if absf(den) < 1e-12:
			continue
		var inv_den := 1.0 / den
		var dx0 := ax - ox
		var dy0 := ay - oy
		var t := (dx0 * ey - dy0 * ex) * inv_den
		if t < 0.0 or t > max_range_in or t >= best_t:
			continue
		var u_seg := (dx0 * uy - dy0 * ux) * inv_den
		if u_seg >= 0.0 and u_seg <= 1.0:
			var snx := seg_slab[sbase + 4]
			var sny := seg_slab[sbase + 5]
			if snx * ux + sny * uy > 0.0:
				snx = -snx
				sny = -sny
			best_t = t
			best_ax = ax; best_ay = ay; best_bx = bx; best_by = by
			best_nx = snx; best_ny = sny
			best_idx = _cached_seg_idx[j]

	if is_inf(best_t):
		_last_hit_dist = -1.0
		return -1.0
	_last_hit_dist = best_t
	_last_hit_ax = best_ax; _last_hit_ay = best_ay
	_last_hit_bx = best_bx; _last_hit_by = best_by
	_last_hit_nx = best_nx; _last_hit_ny = best_ny
	_last_hit_idx = best_idx
	return best_t


func _ray_cast_barriers_cached(
	origin: Vector2,
	angle_rad: float,
	barriers_in: Array,
	max_range_in: float,
	barriers_ver: int = -1
) -> Dictionary:
	if not is_finite(origin.x) or not is_finite(origin.y) or not is_finite(angle_rad):
		return {"hit_dist": -1.0}
	var d := _ray_cast_barriers_fast(origin, angle_rad, barriers_in, max_range_in, barriers_ver)
	if d < 0.0:
		return {"hit_dist": -1.0}
	return {
		"hit_dist": d,
		"seg_a": Vector2(_last_hit_ax, _last_hit_ay),
		"seg_b": Vector2(_last_hit_bx, _last_hit_by),
		"normal": Vector2(_last_hit_nx, _last_hit_ny),
		"barrier_idx": _last_hit_idx,
	}


func update_line_crossing(
	sensor_offset_local_in: Vector2,
	turned_white: bool,
	outer_ring: PackedVector2Array,
	inner_ring: PackedVector2Array,
	noise_scale: float = 1.0,
	suppress_heading_update: bool = false
) -> bool:
	if outer_ring.size() < 3 or inner_ring.size() < 3:
		return false

	var sx := _x[0]
	var sy := _x[1]
	var sth := _x[2]
	var eff_nscale := maxf(1.0, noise_scale) if is_finite(noise_scale) else 1.0
	var xy_trace := get_covariance_xy_trace()
	var cov_scale := 1.0 + maxf(0.0, xy_trace - 2.5) * 1.5
	var damp_head := suppress_heading_update or (xy_trace > 2.5 and eff_nscale > 1.2)
	if matching_mode == "nearest":
		var pt0 := SensorSuite.to_world(Vector3(sx, sy, sth), sensor_offset_local_in)
		var h0 := minf(SensorSuite.ring_distance(pt0, outer_ring), SensorSuite.ring_distance(pt0, inner_ring))
		if not is_finite(h0):
			return false
		var ptx := SensorSuite.to_world(Vector3(sx + 0.01, sy, sth), sensor_offset_local_in)
		var pty := SensorSuite.to_world(Vector3(sx, sy + 0.01, sth), sensor_offset_local_in)
		var ptt := SensorSuite.to_world(Vector3(sx, sy, sth + 0.001), sensor_offset_local_in)
		var hx := minf(SensorSuite.ring_distance(ptx, outer_ring), SensorSuite.ring_distance(ptx, inner_ring))
		var hy := minf(SensorSuite.ring_distance(pty, outer_ring), SensorSuite.ring_distance(pty, inner_ring))
		var ht := minf(SensorSuite.ring_distance(ptt, outer_ring), SensorSuite.ring_distance(ptt, inner_ring))
		if not is_finite(hx) or not is_finite(hy) or not is_finite(ht):
			return false
		var r_near := (0.15 * eff_nscale) * (0.15 * eff_nscale) * cov_scale
		var h2_n := 0.0 if damp_head else (ht - h0) * 1000.0
		var ok_near := _scalar_update_4((hx - h0) * 100.0, (hy - h0) * 100.0, h2_n, 0.0, -h0, r_near, 3.0)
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
	var eff_line_sigma := LINE_NOISE_IN * eff_nscale
	var r_var := (eff_line_sigma * eff_line_sigma + (length * length) / 12.0) * cov_scale

	var rp0 := SensorSuite.to_world(Vector3(sx, sy, sth), sensor_offset_local_in)
	var rh0 := SensorSuite.ring_distance(Vector2(rp0.x + bx, rp0.y + by), ring)
	if not is_finite(rh0):
		return false
	var rpx := SensorSuite.to_world(Vector3(sx + 0.01, sy, sth), sensor_offset_local_in)
	var rpy := SensorSuite.to_world(Vector3(sx, sy + 0.01, sth), sensor_offset_local_in)
	var rpt := SensorSuite.to_world(Vector3(sx, sy, sth + 0.001), sensor_offset_local_in)
	var rhx := SensorSuite.ring_distance(Vector2(rpx.x + bx, rpx.y + by), ring)
	var rhy := SensorSuite.ring_distance(Vector2(rpy.x + bx, rpy.y + by), ring)
	var rht := SensorSuite.ring_distance(Vector2(rpt.x + bx, rpt.y + by), ring)
	if not is_finite(rhx) or not is_finite(rhy) or not is_finite(rht):
		return false

	var h2_ring := 0.0 if damp_head else (rht - rh0) * 1000.0
	var ok := _scalar_update_4((rhx - rh0) * 100.0, (rhy - rh0) * 100.0, h2_ring, 0.0, -rh0, r_var, 3.0)
	if ok:
		line_updates += 1
	return ok


func _point_inside_any_barrier_pad(px: float, py: float, pad_in: float = 1.0) -> bool:
	if px < 1.0 + pad_in or px > 95.0 - pad_in or py < 1.0 + pad_in or py > 47.0 - pad_in:
		return true
	for i in range(_cached_aabb_count):
		var base := i * 4
		if (
			px >= _cached_aabb_slab[base] - pad_in
			and px <= _cached_aabb_slab[base + 2] + pad_in
			and py >= _cached_aabb_slab[base + 1] - pad_in
			and py <= _cached_aabb_slab[base + 3] + pad_in
		):
			return true
	return false


func _score_tof_candidate(
	cand: Vector3,
	ray_samples: Array,
	barriers_in: Array,
	max_range_in: float,
	barriers_ver: int = -1,
	fov_cone_deg: float = 0.0,
	subray_count: int = 1
) -> Dictionary:
	var c := cos(cand.z)
	var s := sin(cand.z)
	var use_cone := is_finite(fov_cone_deg) and fov_cone_deg > 0.0 and subray_count > 1
	var half_cone := deg_to_rad(0.5 * fov_cone_deg) if use_cone else 0.0
	var inliers := 0
	var cost := 0.0
	for rs in ray_samples:
		var ol: Vector2 = rs["origin_local_in"]
		var al := float(rs["angle_local_rad"])
		var meas := float(rs["range_in"])
		var ro := Vector2(cand.x + ol.x * c - ol.y * s, cand.y + ol.x * s + ol.y * c)
		var pred := -1.0
		if use_cone:
			var best_d := INF
			var base_ang := cand.z + al
			for si in range(subray_count):
				var frac := -1.0 + 2.0 * float(si) / float(subray_count - 1)
				var sd := _ray_cast_barriers_fast(ro, base_ang + frac * half_cone, barriers_in, max_range_in, barriers_ver)
				if sd >= 0.0 and sd < best_d:
					best_d = sd
			if not is_inf(best_d):
				pred = best_d
		else:
			pred = _ray_cast_barriers_fast(ro, cand.z + al, barriers_in, max_range_in, barriers_ver)
		if pred < 0.0:
			cost += 2.5
			continue
		var err := absf(meas - pred)
		if err <= 1.5:
			inliers += 1
		cost += minf(err, 2.5)
	return {"inliers": inliers, "cost": cost}


static func _recovery_prior_penalty(dth_abs: float, dxy_len: float, unbounded_cov: bool) -> float:
	var xy_pen := (0.10 if unbounded_cov else 0.22) * dxy_len
	if unbounded_cov:
		return 0.08 * dth_abs + xy_pen
	var flip_pen := (1.20 * (dth_abs - 0.5 * PI) / (0.5 * PI)) if dth_abs > 0.5 * PI else 0.0
	return 0.18 * dth_abs + flip_pen + xy_pen


static func _yaw_sector_bin(yaw_rad: float) -> int:
	var norm := fposmod(yaw_rad + PI, TAU)
	return clampi(int(floor(norm / (TAU / 12.0))), 0, 11)


func recover_yaw_from_tof_rays(
	ray_samples: Array,
	barriers_in: Array,
	max_range_in: float = SensorSuite.MAX_RANGE_IN,
	fov_cone_deg: float = 0.0,
	subray_count: int = 1,
	barriers_ver: int = -1
) -> Dictionary:
	if ray_samples.size() < 4 or not _ensure_barrier_cache(barriers_in, barriers_ver):
		return {"applied": false, "reason": "insufficient_rays"}
	_ensure_p_matrix()
	var cov_xy_tr := float(_P[0][0]) + float(_P[1][1])
	var p_th := float(_P[2][2])
	var unbounded_cov := cov_xy_tr > 25.0 or p_th > 1.0
	var cur_pose := get_pose_in()
	var cur_eval := _score_tof_candidate(cur_pose, ray_samples, barriers_in, max_range_in, barriers_ver, fov_cone_deg, subray_count)
	var cur_inliers := int(cur_eval["inliers"])
	var cur_cost := float(cur_eval["cost"])

	# If the current pose already explains nearly all rays cleanly (e.g. G02 wall shift or 1-2 unmapped plush rays),
	# never risk a discontinuous pose snap.
	if not unbounded_cov and cur_inliers >= maxi(4, ray_samples.size() - 1) and cur_cost <= 1.25 * float(ray_samples.size()):
		return {"applied": false, "reason": "already_consistent", "cur_inliers": cur_inliers, "best_inliers": cur_inliers}

	var best_pose := cur_pose
	var best_inliers := cur_inliers
	var best_score := cur_cost

	# Track per-30-deg yaw sector peak by unified penalized score (cost + prior) so false
	# 180-deg parallel-wall symmetries cannot bypass the yaw/spatial prior via 1 extra inlier.
	var sec_inliers: Array[int] = []
	var sec_scores: Array[float] = []
	var sec_yaws: Array[float] = []
	for _bi in range(12):
		sec_inliers.append(-1)
		sec_scores.append(INF)
		sec_yaws.append(0.0)

	var cur_bin := _yaw_sector_bin(cur_pose.z)
	sec_inliers[cur_bin] = cur_inliers
	sec_scores[cur_bin] = cur_cost
	sec_yaws[cur_bin] = cur_pose.z

	# Pass 1a: pure yaw sweep [-75, +75] deg (step 3 deg) at current (x, y) first so valid
	# position does not trade off against yaw via (dx, dy) ambiguity between parallel walls.
	# Wide >75 deg sweep is ONLY permitted when covariance is genuinely unbounded AND current pose has <= 1 inlier.
	var allow_wide_yaw := unbounded_cov and cur_inliers <= 1
	var pure_best_inliers := cur_inliers
	var pure_best_score := cur_cost
	var pure_best_pose := cur_pose
	if not _point_inside_any_barrier_pad(cur_pose.x, cur_pose.y, 1.0):
		for deg_i in range(-25, 26):
			var dyaw := deg_to_rad(float(deg_i * 3))
			var cand := Vector3(cur_pose.x, cur_pose.y, SensorSuite.wrap_angle(cur_pose.z + dyaw))
			var ev := _score_tof_candidate(cand, ray_samples, barriers_in, max_range_in, barriers_ver, fov_cone_deg, subray_count)
			var inl := int(ev["inliers"])
			var sc := float(ev["cost"]) + _recovery_prior_penalty(absf(dyaw), 0.0, unbounded_cov)
			var b := _yaw_sector_bin(cand.z)
			if sc < sec_scores[b]:
				sec_inliers[b] = inl
				sec_scores[b] = sc
				sec_yaws[b] = cand.z
			if inl >= 4 and sc < pure_best_score:
				pure_best_inliers = inl
				pure_best_score = sc
				pure_best_pose = cand
		if allow_wide_yaw and pure_best_inliers < ray_samples.size():
			for deg_w in range(-36, 37):
				if absf(float(deg_w * 5)) <= 75.0:
					continue
				var dyaw_w := deg_to_rad(float(deg_w * 5))
				var cand_w := Vector3(cur_pose.x, cur_pose.y, SensorSuite.wrap_angle(cur_pose.z + dyaw_w))
				var ev_w := _score_tof_candidate(cand_w, ray_samples, barriers_in, max_range_in, barriers_ver, fov_cone_deg, subray_count)
				var inl_w := int(ev_w["inliers"])
				var sc_w := float(ev_w["cost"]) + _recovery_prior_penalty(absf(dyaw_w), 0.0, unbounded_cov)
				var bw := _yaw_sector_bin(cand_w.z)
				if sc_w < sec_scores[bw]:
					sec_inliers[bw] = inl_w
					sec_scores[bw] = sc_w
					sec_yaws[bw] = cand_w.z
				if inl_w >= 4 and sc_w < pure_best_score:
					pure_best_inliers = inl_w
					pure_best_score = sc_w
					pure_best_pose = cand_w

	# Fine 1-deg yaw polish at current (x, y)
	if pure_best_inliers >= 4:
		var pure_center := pure_best_pose
		for fdeg in range(-3, 4):
			var cand_f := Vector3(cur_pose.x, cur_pose.y, SensorSuite.wrap_angle(pure_center.z + deg_to_rad(float(fdeg))))
			var dth_tot := absf(SensorSuite.wrap_angle(cand_f.z - cur_pose.z))
			if (not allow_wide_yaw) and dth_tot > deg_to_rad(78.0):
				continue
			var ev_f := _score_tof_candidate(cand_f, ray_samples, barriers_in, max_range_in, barriers_ver, fov_cone_deg, subray_count)
			var inl_f := int(ev_f["inliers"])
			var sc_f := float(ev_f["cost"]) + _recovery_prior_penalty(dth_tot, 0.0, unbounded_cov)
			var bf := _yaw_sector_bin(cand_f.z)
			if sc_f < sec_scores[bf]:
				sec_inliers[bf] = inl_f
				sec_scores[bf] = sc_f
				sec_yaws[bf] = cand_f.z
			if inl_f >= 4 and sc_f < pure_best_score:
				pure_best_inliers = inl_f
				pure_best_score = sc_f
				pure_best_pose = cand_f

	best_pose = pure_best_pose
	best_inliers = pure_best_inliers
	best_score = pure_best_score

	# Pass 1b + 2: only search (dx, dy) grid if pure-yaw did not find strong full-ray consensus
	if pure_best_inliers < ray_samples.size() or pure_best_score > 0.35 * float(ray_samples.size()):
		var xy_shifts: Array[Vector2] = [
			Vector2(-2.0, 0.0), Vector2(2.0, 0.0),
			Vector2(0.0, -2.0), Vector2(0.0, 2.0),
		]
		for sh in xy_shifts:
			var cx := cur_pose.x + sh.x
			var cy := cur_pose.y + sh.y
			if _point_inside_any_barrier_pad(cx, cy, 1.0):
				continue
			var sh_len := sh.length()
			for deg_i in range(-25, 26):
				var dyaw := deg_to_rad(float(deg_i * 3))
				var cand := Vector3(cx, cy, SensorSuite.wrap_angle(cur_pose.z + dyaw))
				var ev := _score_tof_candidate(cand, ray_samples, barriers_in, max_range_in, barriers_ver, fov_cone_deg, subray_count)
				var inl := int(ev["inliers"])
				var sc := float(ev["cost"]) + _recovery_prior_penalty(absf(dyaw), sh_len, unbounded_cov)
				var bs := _yaw_sector_bin(cand.z)
				if sc < sec_scores[bs]:
					sec_inliers[bs] = inl
					sec_scores[bs] = sc
					sec_yaws[bs] = cand.z
				if inl >= 4 and sc < best_score:
					best_inliers = inl
					best_score = sc
					best_pose = cand
		if best_inliers < 4 and unbounded_cov:
			var coarse_shifts: Array[Vector2] = [
				Vector2(-5.0, 0.0), Vector2(5.0, 0.0), Vector2(0.0, -5.0), Vector2(0.0, 5.0),
				Vector2(-10.0, 0.0), Vector2(10.0, 0.0),
			]
			var deg_ci_lim := 12 if allow_wide_yaw else 5
			for shc in coarse_shifts:
				var cxc := cur_pose.x + shc.x
				var cyc := cur_pose.y + shc.y
				if cxc < 3.0 or cxc > 93.0 or cyc < 3.0 or cyc > 45.0:
					continue
				if _point_inside_any_barrier_pad(cxc, cyc, 1.0):
					continue
				var shc_len := shc.length()
				for deg_ci in range(-deg_ci_lim, deg_ci_lim + 1):
					var dyawc := deg_to_rad(float(deg_ci * 15))
					var candc := Vector3(cxc, cyc, SensorSuite.wrap_angle(cur_pose.z + dyawc))
					var evc := _score_tof_candidate(candc, ray_samples, barriers_in, max_range_in, barriers_ver, fov_cone_deg, subray_count)
					var inlc := int(evc["inliers"])
					var scc := float(evc["cost"]) + _recovery_prior_penalty(absf(dyawc), shc_len, unbounded_cov)
					var bc := _yaw_sector_bin(candc.z)
					if scc < sec_scores[bc]:
						sec_inliers[bc] = inlc
						sec_scores[bc] = scc
						sec_yaws[bc] = candc.z
					if inlc >= 4 and scc < best_score:
						best_inliers = inlc
						best_score = scc
						best_pose = candc
		if best_inliers >= 4:
			var center_best := best_pose
			for dx_i in range(-1, 2):
				for dy_i in range(-1, 2):
					var fx := center_best.x + float(dx_i) * 0.75
					var fy := center_best.y + float(dy_i) * 0.75
					if _point_inside_any_barrier_pad(fx, fy, 1.0):
						continue
					for fdeg in range(-3, 4):
						var cand_f := Vector3(fx, fy, SensorSuite.wrap_angle(center_best.z + deg_to_rad(float(fdeg))))
						var dth_tot := absf(SensorSuite.wrap_angle(cand_f.z - cur_pose.z))
						if (not allow_wide_yaw) and dth_tot > deg_to_rad(78.0):
							continue
						var dxy_tot := Vector2(cand_f.x - cur_pose.x, cand_f.y - cur_pose.y).length()
						var ev_f := _score_tof_candidate(cand_f, ray_samples, barriers_in, max_range_in, barriers_ver, fov_cone_deg, subray_count)
						var inl_f := int(ev_f["inliers"])
						var sc_f := float(ev_f["cost"]) + _recovery_prior_penalty(dth_tot, dxy_tot, unbounded_cov)
						if inl_f >= 4 and sc_f < best_score:
							best_inliers = inl_f
							best_score = sc_f
							best_pose = cand_f

	# Evaluate strongest distinct runner-up mode (>= 30 deg separated in yaw)
	var ru_inliers := -1
	var ru_score := INF
	for bi in range(12):
		if sec_inliers[bi] < 0:
			continue
		if absf(SensorSuite.wrap_angle(sec_yaws[bi] - best_pose.z)) < deg_to_rad(30.0):
			continue
		if sec_scores[bi] < ru_score:
			ru_inliers = sec_inliers[bi]
			ru_score = sec_scores[bi]

	var yaw_shift_abs := absf(SensorSuite.wrap_angle(best_pose.z - cur_pose.z))
	var is_large_flip := yaw_shift_abs > 0.5 * PI
	if is_large_flip and not allow_wide_yaw:
		return {
			"applied": false,
			"reason": "blocked_large_flip",
			"cur_inliers": cur_inliers,
			"best_inliers": best_inliers,
			"runner_up_inliers": ru_inliers,
		}
	var is_big_jump := yaw_shift_abs > deg_to_rad(40.0)
	var majority_inliers := maxi(4, int(ceil(0.75 * float(ray_samples.size()))))
	var req_inliers := maxi(4, ray_samples.size() - 1) if is_large_flip else (majority_inliers if is_big_jump else 4)
	var req_cost_drop := 1.50 if is_large_flip else (1.20 if is_big_jump else 0.75)
	var req_ru_margin := 1.00 if is_large_flip else (0.75 if is_big_jump else 0.45)
	var min_inlier_gain := 2 if (is_big_jump and not unbounded_cov and cur_inliers >= 2) else 0

	var improved := (best_inliers >= req_inliers) and (best_score < cur_cost - req_cost_drop) and (best_inliers >= cur_inliers + min_inlier_gain)
	var unique_margin := (ru_inliers < 0) or (best_score <= ru_score - req_ru_margin)
	if not improved or not unique_margin:
		return {
			"applied": false,
			"reason": "ambiguous_mode" if (improved and not unique_margin) else "no_improvement",
			"cur_inliers": cur_inliers,
			"best_inliers": best_inliers,
			"runner_up_inliers": ru_inliers,
		}

	_x[0] = best_pose.x
	_x[1] = best_pose.y
	_x[2] = best_pose.z
	_before = best_pose
	_after = best_pose
	_ensure_p_matrix()
	var post_pxy := clampf(maxf(float(_P[0][0]), float(_P[1][1])), 1.5, 2.5)
	var post_pth := clampf(float(_P[2][2]), 0.08, 0.15)
	_P[0][0] = post_pxy; _P[0][1] = 0.0;      _P[0][2] = 0.0;      _P[0][3] = 0.0
	_P[1][0] = 0.0;      _P[1][1] = post_pxy; _P[1][2] = 0.0;      _P[1][3] = 0.0
	_P[2][0] = 0.0;      _P[2][1] = 0.0;      _P[2][2] = post_pth; _P[2][3] = 0.0
	_P[3][0] = 0.0;      _P[3][1] = 0.0;      _P[3][2] = 0.0;      _P[3][3] = maxf(1e-6, float(_P[3][3]))
	return {
		"applied": true,
		"pose_in": best_pose,
		"cur_inliers": cur_inliers,
		"best_inliers": best_inliers,
		"runner_up_inliers": ru_inliers,
		"yaw_shift_deg": rad_to_deg(SensorSuite.wrap_angle(best_pose.z - cur_pose.z)),
	}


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
	if H.size() < 4:
		return false
	return _scalar_update_4(H[0], H[1], H[2], H[3], innov, r_var, gate_sigma)


func _scalar_update_4(
	h0: float,
	h1: float,
	h2: float,
	h3: float,
	innov: float,
	r_var: float,
	gate_sigma: float
) -> bool:
	if not is_finite(innov) or not is_finite(r_var) or r_var <= 0.0:
		return false
	_ensure_p_matrix()
	var r0: Array = _P[0]
	var r1: Array = _P[1]
	var r2: Array = _P[2]
	var r3: Array = _P[3]
	var p00 := float(r0[0])
	var p01 := float(r0[1])
	var p02 := float(r0[2])
	var p03 := float(r0[3])
	var p10 := float(r1[0])
	var p11 := float(r1[1])
	var p12 := float(r1[2])
	var p13 := float(r1[3])
	var p20 := float(r2[0])
	var p21 := float(r2[1])
	var p22 := float(r2[2])
	var p23 := float(r2[3])
	var p30 := float(r3[0])
	var p31 := float(r3[1])
	var p32 := float(r3[2])
	var p33 := float(r3[3])

	var ph0 := p00 * h0 + p01 * h1 + p02 * h2 + p03 * h3
	var ph1 := p10 * h0 + p11 * h1 + p12 * h2 + p13 * h3
	var ph2 := p20 * h0 + p21 * h1 + p22 * h2 + p23 * h3
	var ph3 := p30 * h0 + p31 * h1 + p32 * h2 + p33 * h3

	var S := r_var + h0 * ph0 + h1 * ph1 + h2 * ph2 + h3 * ph3
	if not is_finite(S) or S <= 1e-12 or S < 0.9 * r_var:
		return false
	if innov * innov > gate_sigma * gate_sigma * S:
		return false

	var inv_s := 1.0 / S
	var k0 := ph0 * inv_s
	var k1 := ph1 * inv_s
	var k2 := ph2 * inv_s
	var k3 := ph3 * inv_s

	# Unrolled Joseph stabilized covariance update:
	# P_new = (I - K*H) * P * (I - K*H)^T + K * r_var * K^T (zero heap allocations)
	var hp0 := h0 * p00 + h1 * p10 + h2 * p20 + h3 * p30
	var hp1 := h0 * p01 + h1 * p11 + h2 * p21 + h3 * p31
	var hp2 := h0 * p02 + h1 * p12 + h2 * p22 + h3 * p32
	var hp3 := h0 * p03 + h1 * p13 + h2 * p23 + h3 * p33

	var b00 := p00 - k0 * hp0; var b01 := p01 - k0 * hp1; var b02 := p02 - k0 * hp2; var b03 := p03 - k0 * hp3
	var b10 := p10 - k1 * hp0; var b11 := p11 - k1 * hp1; var b12 := p12 - k1 * hp2; var b13 := p13 - k1 * hp3
	var b20 := p20 - k2 * hp0; var b21 := p21 - k2 * hp1; var b22 := p22 - k2 * hp2; var b23 := p23 - k2 * hp3
	var b30 := p30 - k3 * hp0; var b31 := p31 - k3 * hp1; var b32 := p32 - k3 * hp2; var b33 := p33 - k3 * hp3

	var bh0 := b00 * h0 + b01 * h1 + b02 * h2 + b03 * h3
	var bh1 := b10 * h0 + b11 * h1 + b12 * h2 + b13 * h3
	var bh2 := b20 * h0 + b21 * h1 + b22 * h2 + b23 * h3
	var bh3 := b30 * h0 + b31 * h1 + b32 * h2 + b33 * h3

	var n00 := b00 - k0 * bh0 + k0 * r_var * k0
	var n01 := b01 - k1 * bh0 + k0 * r_var * k1
	var n02 := b02 - k2 * bh0 + k0 * r_var * k2
	var n03 := b03 - k3 * bh0 + k0 * r_var * k3

	var n10 := b10 - k0 * bh1 + k1 * r_var * k0
	var n11 := b11 - k1 * bh1 + k1 * r_var * k1
	var n12 := b12 - k2 * bh1 + k1 * r_var * k2
	var n13 := b13 - k3 * bh1 + k1 * r_var * k3

	var n20 := b20 - k0 * bh2 + k2 * r_var * k0
	var n21 := b21 - k1 * bh2 + k2 * r_var * k1
	var n22 := b22 - k2 * bh2 + k2 * r_var * k2
	var n23 := b23 - k3 * bh2 + k2 * r_var * k3

	var n30 := b30 - k0 * bh3 + k3 * r_var * k0
	var n31 := b31 - k1 * bh3 + k3 * r_var * k1
	var n32 := b32 - k2 * bh3 + k3 * r_var * k2
	var n33 := b33 - k3 * bh3 + k3 * r_var * k3

	if (
		not is_finite(n00) or not is_finite(n11) or not is_finite(n22) or not is_finite(n33)
		or n00 <= 0.0 or n11 <= 0.0 or n22 <= 0.0 or n33 < 0.0
	):
		return false

	_x[0] += k0 * innov
	_x[1] += k1 * innov
	_x[2] = SensorSuite.wrap_angle(_x[2] + k2 * innov)
	_x[3] += k3 * innov

	var s01 := 0.5 * (n01 + n10)
	var s02 := 0.5 * (n02 + n20)
	var s03 := 0.5 * (n03 + n30)
	var s12 := 0.5 * (n12 + n21)
	var s13 := 0.5 * (n13 + n31)
	var s23 := 0.5 * (n23 + n32)
	r0[0] = n00; r0[1] = s01; r0[2] = s02; r0[3] = s03
	r1[0] = s01; r1[1] = n11; r1[2] = s12; r1[3] = s13
	r2[0] = s02; r2[1] = s12; r2[2] = n22; r2[3] = s23
	r3[0] = s03; r3[1] = s13; r3[2] = s23; r3[3] = n33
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
