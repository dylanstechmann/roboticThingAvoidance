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

	var polys := SensorSuite.barriers_to_polygons(barriers_in)
	if polys.is_empty():
		range_rejected += 1
		return false

	var base_pose := Vector3(_x[0], _x[1], _x[2])
	var h0 := SensorSuite.ray_cast_polygons(
		SensorSuite.to_world(base_pose, ray_origin_local_in),
		base_pose.z + ray_angle_local,
		polys,
		max_range_in
	)
	if h0 < 0.0:
		range_rejected += 1
		return false

	var eps: Array[float] = [0.01, 0.01, 0.001, 0.001]
	var H: Array[float] = [0.0, 0.0, 0.0, 0.0]
	for i in range(3):
		var xp: Array[float] = [_x[0], _x[1], _x[2]]
		xp[i] += eps[i]
		var p_pert := Vector3(xp[0], xp[1], xp[2])
		var hp := SensorSuite.ray_cast_polygons(
			SensorSuite.to_world(p_pert, ray_origin_local_in),
			p_pert.z + ray_angle_local,
			polys,
			max_range_in
		)
		if hp < 0.0:
			range_rejected += 1
			return false
		H[i] = (hp - h0) / eps[i]

	# Reject corner-grazing finite-difference discontinuities (a ray skipping past a divider/wall corner
	# yields |H| >> 100 and can destabilize or teleport the EKF across the arena).
	if absf(H[0]) > 25.0 or absf(H[1]) > 25.0 or absf(H[2]) > 400.0:
		range_rejected += 1
		return false

	var ok := _scalar_update(H, measured_in - h0, range_noise_in * range_noise_in, gate_sigma)
	if ok:
		range_updates += 1
	else:
		range_rejected += 1
	return ok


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
