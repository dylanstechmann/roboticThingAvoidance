class_name SensorSuite
extends RefCounted

const MAX_RANGE_IN := 40.0
const TOF_NOISE_IN := 0.3
const TOF_DROPOUT := 0.05
const VEHICLE_GATE_IN := 2.0
const CENTRE_Y_IN := 24.0

const CAMERA_FORWARD_IN := 4.5
const CAMERA_FOV_RAD := PI * 0.25
const CAMERA_MAX_RANGE_IN := 36.0
const TAG_INNER_QUAD_MM := 37.8
const TAG_INNER_QUAD_IN := 37.8 / 25.4
const TAG_OBLIQUE_COS_MIN := 0.25
const CAMERA_MOTION_BLUR_W_RAD_S := 2.2
const POCKET_SENSOR_MAX_RANGE_MM := 150.0
const POCKET_SENSOR_SEATED_MM := 14.5
const POCKET_SENSOR_NOISE_MM := 2.0
const POCKET_SENSOR_DROPOUT := 0.01

const VEHICLE_RAYS_5 := [
	{"index": 0, "forward_in": 5.0, "lateral_in": 0.0, "angle_rad": 0.0},
	{"index": 1, "forward_in": 5.0, "lateral_in": 2.0, "angle_rad": 0.3490658503988659},
	{"index": 2, "forward_in": 5.0, "lateral_in": -2.0, "angle_rad": -0.3490658503988659},
	{"index": 3, "forward_in": 3.0, "lateral_in": 2.5, "angle_rad": 0.5585053606381855},
	{"index": 4, "forward_in": 3.0, "lateral_in": -2.5, "angle_rad": -0.5585053606381855},
]

const VEHICLE_RAYS_9 := [
	{"index": 0, "forward_in": 5.0, "lateral_in": 0.0, "angle_rad": 0.0},
	{"index": 1, "forward_in": 5.0, "lateral_in": 1.2, "angle_rad": 0.17453292519943295},
	{"index": 2, "forward_in": 5.0, "lateral_in": -1.2, "angle_rad": -0.17453292519943295},
	{"index": 3, "forward_in": 5.0, "lateral_in": 2.0, "angle_rad": 0.3490658503988659},
	{"index": 4, "forward_in": 5.0, "lateral_in": -2.0, "angle_rad": -0.3490658503988659},
	{"index": 5, "forward_in": 3.0, "lateral_in": 2.5, "angle_rad": 0.5585053606381855},
	{"index": 6, "forward_in": 3.0, "lateral_in": -2.5, "angle_rad": -0.5585053606381855},
	{"index": 7, "forward_in": 2.0, "lateral_in": 3.5, "angle_rad": 0.8726646259971648},
	{"index": 8, "forward_in": 2.0, "lateral_in": -3.5, "angle_rad": -0.8726646259971648},
]

const EKF_WALL_RAYS := [
	{"index": 0, "forward_in": 5.0, "lateral_in": 2.0, "angle_rad": 0.5235987755982988},
	{"index": 1, "forward_in": 5.0, "lateral_in": -2.0, "angle_rad": -0.5235987755982988},
	{"index": 2, "forward_in": 0.0, "lateral_in": 5.0, "angle_rad": 1.5707963267948966},
	{"index": 3, "forward_in": 0.0, "lateral_in": -5.0, "angle_rad": -1.5707963267948966},
]

const REFLECTANCE_OFFSETS: Array[Vector2] = [
	Vector2(4.5, -2.1),
	Vector2(4.5, -1.5),
	Vector2(4.5, -0.9),
	Vector2(4.5, -0.3),
	Vector2(4.5, 0.3),
	Vector2(4.5, 0.9),
	Vector2(4.5, 1.5),
	Vector2(4.5, 2.1),
]

const DEFAULT_OUTER_RING: Array = [
	[35.84, 17.484],
	[43.6, 11.53],
	[80.246, 11.53],
	[88.005, 17.484],
	[88.005, 30.516],
	[80.245, 36.47],
	[43.6, 36.47],
	[35.84, 30.515],
]

const DEFAULT_INNER_RING: Array = [
	[36.74, 17.864],
	[43.6, 12.429],
	[80.246, 12.429],
	[87.105, 17.864],
	[87.105, 30.136],
	[80.245, 35.57],
	[43.6, 35.57],
	[36.74, 30.135],
]


class VehicleMap extends RefCounted:
	const MAX_TRACK_POINTS := 28
	const MAX_CLUSTERS := 10
	const HIGH_COV_CLUSTER_GATE := 8.0
	const AGE_DECAY := 0.94
	const OUTLIER_GATE_IN := 8.5
	const OBB_MIN_HITS := 5
	const OBB_MIN_EIG_RATIO := 1.6
	const OBB_MIN_ORTHO_SPAN_IN := 1.4
	const OBB_FACE_TOL_IN := 0.55

	var min_hits: int = 3
	var cluster_in: float = 6.0
	var guide_length_in: float = 8.55
	var guide_width_in: float = 8.2
	var centre_y_in: float = CENTRE_Y_IN
	var estimate_center: bool = false
	var clusters: Array[Dictionary] = []
	var last_pose_in: Vector3 = Vector3.ZERO
	var _version: int = 0
	var _cached_veh_ver: int = -1
	var _cached_veh_inflate: float = -1.0
	var _cached_veh_list: Array[Dictionary] = []
	var _last_add_t_s: float = -1.0

	static func compute_cov_clearance_inflate_in(ekf_cov_xy_trace: float) -> float:
		if not is_finite(ekf_cov_xy_trace):
			return 0.0
		return clampf(sqrt(maxf(0.0, ekf_cov_xy_trace)), 0.0, 2.5)

	func _init(
		p_min_hits: int = 3,
		p_cluster_in: float = 6.0,
		p_guide_length_in: float = 8.55,
		p_guide_width_in: float = 8.2,
		p_centre_y_in: float = CENTRE_Y_IN,
		p_estimate_center: bool = false
	) -> void:
		min_hits = maxi(1, p_min_hits)
		cluster_in = maxf(0.1, p_cluster_in)
		guide_length_in = maxf(0.1, p_guide_length_in)
		guide_width_in = maxf(0.1, p_guide_width_in)
		centre_y_in = p_centre_y_in
		estimate_center = p_estimate_center

	func _cluster_estimated_center(c: Dictionary) -> Vector2:
		if not estimate_center or not c.has("min_x"):
			return Vector2(float(c["cx"]), float(c["cy"]))
		var min_x := float(c["min_x"])
		var max_x := float(c["max_x"])
		var min_y := float(c["min_y"])
		var max_y := float(c["max_y"])
		var span_x := maxf(0.0, max_x - min_x)
		var span_y := maxf(0.0, max_y - min_y)
		var cnt := maxf(1.0, float(c.get("count", 1)))
		var dir_x := float(c.get("dir_sx", 0.0)) / cnt
		var dir_y := float(c.get("dir_sy", 0.0)) / cnt
		# When noisy ToF/EKF outliers stretch raw hit bounds physically beyond the obstacle
		# footprint (> guide + 0.30 in), or create a symmetric Gaussian front-face hit cloud
		# (nonzero outer + inner tails on the approached face), apply directional quantile
		# trimming so front-face noise does not systematically shift the estimated obstacle center
		# toward the robot. Clean zero-noise hit bounds are left untouched.
		var pts: Array = c.get("points", [])
		var bounds_stretched := span_x > guide_length_in + 0.30 or span_y > guide_width_in + 0.30
		if pts.size() >= 16 and bounds_stretched:
			var trim_k := maxi(1, int(floor(float(pts.size()) * 0.05)))
			var xs: Array[float] = []
			for p_v in pts:
				if p_v is Vector2:
					xs.append((p_v as Vector2).x)
			if xs.size() > 2 * trim_k:
				xs.sort()
				var xn := xs.size()
				var p05 := xs[trim_k]
				var p20 := xs[int(floor(float(xn - 1) * 0.20))]
				var p50 := xs[int(floor(float(xn - 1) * 0.50))]
				var p80 := xs[int(floor(float(xn - 1) * 0.80))]
				var p95 := xs[xn - 1 - trim_k]
				var iqr_x := maxf(0.0, p95 - p05)
				var noisy_front_cloud := (
					absf(dir_x) >= 0.70
					and iqr_x < 0.72 * guide_length_in
					and minf(p50 - p05, p95 - p50) >= 0.28
				)
				if noisy_front_cloud:
					min_x = p50
					max_x = p50
					span_x = 0.0
				elif span_x > guide_length_in + 0.30:
					if dir_x >= 0.65:
						min_x = p20
						max_x = p95
					elif dir_x <= -0.65:
						min_x = p05
						max_x = p80
					else:
						min_x = p05
						max_x = p95
					span_x = maxf(0.0, max_x - min_x)
			if span_y > guide_width_in + 0.30:
				var ys: Array[float] = []
				for p_v in pts:
					if p_v is Vector2:
						ys.append((p_v as Vector2).y)
				if ys.size() > 2 * trim_k:
					ys.sort()
					min_y = ys[trim_k]
					max_y = ys[ys.size() - 1 - trim_k]
					span_y = maxf(0.0, max_y - min_y)
		var mid_x := 0.5 * (min_x + max_x)
		var mid_y := 0.5 * (min_y + max_y)
		var rem_x := maxf(0.0, guide_length_in - span_x)
		var rem_y := maxf(0.0, guide_width_in - span_y)
		var est_x := mid_x + 0.5 * rem_x * clampf(dir_x, -1.0, 1.0)
		var est_y := mid_y + (0.5 * rem_y * clampf(dir_y, -1.0, 1.0) if absf(dir_y) > 0.35 else 0.0)
		return Vector2(est_x, est_y)

	func _merge_overlapping_clusters(wide_high_cov: bool = false) -> void:
		if not estimate_center or clusters.size() < 2:
			return
		var scale_m := 1.25 if wide_high_cov else 1.0
		var merge_dist := maxf(3.6, 0.78 * minf(guide_length_in, guide_width_in)) * scale_m
		var overlap_dx := maxf(4.6, 0.90 * guide_length_in) * scale_m
		var overlap_dy := maxf(3.8, 0.90 * guide_width_in) * scale_m
		var changed := true
		while changed:
			changed = false
			for i in range(clusters.size()):
				var ci: Dictionary = clusters[i]
				var pi := Vector2(float(ci["cx"]), float(ci["cy"]))
				var merged_j := -1
				for j in range(i + 1, clusters.size()):
					var cj: Dictionary = clusters[j]
					var pj := Vector2(float(cj["cx"]), float(cj["cy"]))
					var d := hypot_v(pi - pj)
					var same_side := (pi.y < centre_y_in) == (pj.y < centre_y_in)
					var box_overlap := same_side and absf(pi.x - pj.x) <= overlap_dx and absf(pi.y - pj.y) <= overlap_dy
					if d <= merge_dist or box_overlap:
						merged_j = j
						break
				if merged_j >= 0:
					var cj: Dictionary = clusters[merged_j]
					ci["count"] = int(ci["count"]) + int(cj["count"])
					ci["clear_hits"] = mini(int(ci.get("clear_hits", 0)), int(cj.get("clear_hits", 0)))
					ci["sx"] = float(ci["sx"]) + float(cj["sx"])
					ci["sy"] = float(ci["sy"]) + float(cj["sy"])
					ci["dir_sx"] = float(ci.get("dir_sx", 0.0)) + float(cj.get("dir_sx", 0.0))
					ci["dir_sy"] = float(ci.get("dir_sy", 0.0)) + float(cj.get("dir_sy", 0.0))
					ci["min_x"] = minf(float(ci["min_x"]), float(cj["min_x"]))
					ci["max_x"] = maxf(float(ci["max_x"]), float(cj["max_x"]))
					ci["min_y"] = minf(float(ci["min_y"]), float(cj["min_y"]))
					ci["max_y"] = maxf(float(ci["max_y"]), float(cj["max_y"]))
					var pts_i: Array = ci["points"]
					var w_i: Array = _ensure_weight_array(ci, pts_i.size())
					var d_i: Array = _ensure_dir_array(ci, pts_i.size())
					var pts_j: Array = cj.get("points", [])
					var w_j: Array = _ensure_weight_array(cj, pts_j.size())
					var d_j: Array = _ensure_dir_array(cj, pts_j.size())
					pts_i.append_array(pts_j)
					w_i.append_array(w_j)
					d_i.append_array(d_j)
					_trim_track_window(ci)
					var ec := _cluster_estimated_center(ci)
					ci["cx"] = ec.x
					ci["cy"] = ec.y
					ci.erase("_obb_cache")
					ci.erase("_obb_cached_cnt")
					clusters.remove_at(merged_j)
					changed = true
					break

	static func _ensure_weight_array(c: Dictionary, target_len: int) -> Array:
		var arr: Array = c.get("point_weights", [])
		if not (arr is Array):
			arr = []
		while arr.size() < target_len:
			arr.append(1.0)
		if arr.size() > target_len:
			arr = arr.slice(arr.size() - target_len)
		c["point_weights"] = arr
		return arr

	static func _ensure_dir_array(c: Dictionary, target_len: int) -> Array:
		var arr: Array = c.get("point_dirs", [])
		if not (arr is Array):
			arr = []
		while arr.size() < target_len:
			arr.append(Vector2.ZERO)
		if arr.size() > target_len:
			arr = arr.slice(arr.size() - target_len)
		c["point_dirs"] = arr
		return arr

	static func _trim_track_window(c: Dictionary) -> void:
		var pts: Array = c.get("points", [])
		if pts.size() <= MAX_TRACK_POINTS:
			return
		var start_idx := pts.size() - MAX_TRACK_POINTS
		pts = pts.slice(start_idx)
		c["points"] = pts
		var weights: Array = _ensure_weight_array(c, start_idx + pts.size())
		c["point_weights"] = weights.slice(weights.size() - pts.size())
		var dirs: Array = _ensure_dir_array(c, start_idx + pts.size())
		c["point_dirs"] = dirs.slice(dirs.size() - pts.size())
		var min_x := INF
		var max_x := -INF
		var min_y := INF
		var max_y := -INF
		for p_v in pts:
			if p_v is Vector2:
				var p: Vector2 = p_v
				min_x = minf(min_x, p.x)
				max_x = maxf(max_x, p.x)
				min_y = minf(min_y, p.y)
				max_y = maxf(max_y, p.y)
		if is_finite(min_x):
			c["min_x"] = min_x
			c["max_x"] = max_x
			c["min_y"] = min_y
			c["max_y"] = max_y

	static func _cluster_cloud_centroid(c: Dictionary) -> Vector2:
		var pts: Array = c.get("points", [])
		if pts.is_empty():
			return Vector2(float(c.get("cx", 0.0)), float(c.get("cy", 0.0)))
		var sx := 0.0
		var sy := 0.0
		var n := 0
		for p_v in pts:
			if p_v is Vector2:
				var p: Vector2 = p_v
				sx += p.x
				sy += p.y
				n += 1
		if n == 0:
			return Vector2(float(c.get("cx", 0.0)), float(c.get("cy", 0.0)))
		return Vector2(sx / float(n), sy / float(n))

	func clear() -> void:
		clusters.clear()
		last_pose_in = Vector3.ZERO
		_version += 1
		_cached_veh_ver = -1
		_cached_veh_list.clear()
		_last_add_t_s = -1.0

	func _prune_and_cap_clusters(t_s: float) -> bool:
		var changed := false
		if t_s >= 0.0:
			var kept: Array[Dictionary] = []
			for c in clusters:
				var cnt := int(c.get("count", 0))
				var last_t := float(c.get("last_seen_t", t_s))
				if cnt < min_hits and (t_s - last_t) > 6.0:
					changed = true
					continue
				kept.append(c)
			if changed:
				clusters = kept
		while clusters.size() > MAX_CLUSTERS:
			var drop_i := 0
			var drop_score := INF
			for i in range(clusters.size()):
				var c: Dictionary = clusters[i]
				var cnt := int(c.get("count", 0))
				var last_t := float(c.get("last_seen_t", 0.0))
				var sc := float(cnt) * 4.0 + last_t
				if sc < drop_score:
					drop_score = sc
					drop_i = i
			clusters.remove_at(drop_i)
			changed = true
		return changed

	func add(hits: Array, pose_in: Vector3, t_s: float = -1.0, cov_xy_trace: float = 0.0) -> void:
		last_pose_in = pose_in
		_last_add_t_s = t_s
		var high_cov_hygiene := is_finite(cov_xy_trace) and cov_xy_trace > HIGH_COV_CLUSTER_GATE
		var decayed_clusters: Dictionary = {}
		var assoc_gate := minf(cluster_in, OUTLIER_GATE_IN)
		var added_any := false
		for h in hits:
			if not (h is Dictionary):
				continue
			var hit: Dictionary = h
			if bool(hit.get("dropped", false)) or not bool(hit.get("is_vehicle", false)):
				continue
			var has_local_ray := (
				is_finite(pose_in.x) and is_finite(pose_in.y) and is_finite(pose_in.z)
				and hit.has("origin_local_in") and (hit["origin_local_in"] is Vector2)
				and hit.has("angle_local_rad") and hit.has("range_in")
			)
			var pt := Vector2.ZERO
			var ray_dir := Vector2.ZERO
			if has_local_ray:
				var r_val := float(hit["range_in"])
				if not is_finite(r_val) or r_val < 0.0:
					continue
				var orig_p := SensorSuite.to_world(pose_in, hit["origin_local_in"] as Vector2)
				var ang_p := pose_in.z + float(hit["angle_local_rad"])
				ray_dir = Vector2(cos(ang_p), sin(ang_p))
				pt = orig_p + ray_dir * r_val
			else:
				var world_pt: Variant = hit.get("world_xy", null)
				if not (world_pt is Vector2):
					continue
				pt = world_pt
				var orig_v: Variant = hit.get("origin_world_in", null)
				if orig_v is Vector2:
					var rv: Vector2 = pt - (orig_v as Vector2)
					if rv.length_squared() > 1e-6:
						ray_dir = rv.normalized()
				elif is_finite(pose_in.x) and is_finite(pose_in.y):
					var rv2 := pt - Vector2(pose_in.x, pose_in.y)
					if rv2.length_squared() > 1e-6:
						ray_dir = rv2.normalized()
			if not is_finite(pt.x) or not is_finite(pt.y):
				continue
			# Reject wall/divider boundary artifacts from noisy I2C/harsh ToF hits in live navigation
			if estimate_center and (
				pt.x < 1.65 or pt.x > 94.35 or pt.y < 1.65 or pt.y > 46.35
				or (pt.x >= 43.4 and pt.x <= 80.6 and pt.y >= 22.9 and pt.y <= 25.1)
				or (pt.x >= 25.8 and pt.x <= 28.65 and pt.y >= 15.35 and pt.y <= 32.65)
			):
				continue

			var best_idx := -1
			var best_dist := INF
			for idx in range(clusters.size()):
				var c: Dictionary = clusters[idx]
				var ref_center := _cluster_estimated_center(c) if estimate_center else Vector2(float(c["cx"]), float(c["cy"]))
				var d := hypot_v(pt - ref_center)
				if d < best_dist:
					best_dist = d
					best_idx = idx

			var joins_existing := best_idx >= 0 and best_dist <= assoc_gate
			if joins_existing:
				var c_chk: Dictionary = clusters[best_idx]
				var pts_chk: Array = c_chk.get("points", [])
				if pts_chk.size() >= 3 and pt.distance_to(_cluster_cloud_centroid(c_chk)) > OUTLIER_GATE_IN:
					joins_existing = false

			if joins_existing:
				added_any = true
				var c: Dictionary = clusters[best_idx]
				var pts: Array = c["points"]
				var weights: Array = _ensure_weight_array(c, pts.size())
				var dirs: Array = _ensure_dir_array(c, pts.size())
				if not decayed_clusters.has(best_idx):
					decayed_clusters[best_idx] = true
					for wi in range(weights.size()):
						weights[wi] = float(weights[wi]) * AGE_DECAY
				var count := int(c["count"]) + 1
				var sx := float(c["sx"]) + pt.x
				var sy := float(c["sy"]) + pt.y
				c["count"] = count
				c["clear_hits"] = 0
				if t_s >= 0.0:
					c["last_seen_t"] = t_s
				c["sx"] = sx
				c["sy"] = sy
				c["dir_sx"] = float(c.get("dir_sx", 0.0)) + ray_dir.x
				c["dir_sy"] = float(c.get("dir_sy", 0.0)) + ray_dir.y
				c["min_x"] = minf(float(c.get("min_x", pt.x)), pt.x)
				c["max_x"] = maxf(float(c.get("max_x", pt.x)), pt.x)
				c["min_y"] = minf(float(c.get("min_y", pt.y)), pt.y)
				c["max_y"] = maxf(float(c.get("max_y", pt.y)), pt.y)
				pts.append(pt)
				weights.append(1.0)
				dirs.append(ray_dir)
				_trim_track_window(c)
				c["_obb_dirty"] = true
				if estimate_center:
					var ec := _cluster_estimated_center(c)
					c["cx"] = ec.x
					c["cy"] = ec.y
				else:
					c["cx"] = sx / float(count)
					c["cy"] = sy / float(count)
			elif not high_cov_hygiene:
				added_any = true
				var nc := {
					"cx": pt.x,
					"cy": pt.y,
					"sx": pt.x,
					"sy": pt.y,
					"dir_sx": ray_dir.x,
					"dir_sy": ray_dir.y,
					"min_x": pt.x,
					"max_x": pt.x,
					"min_y": pt.y,
					"max_y": pt.y,
					"count": 1,
					"clear_hits": 0,
					"last_seen_t": maxf(0.0, t_s),
					"points": [pt],
					"point_weights": [1.0],
					"point_dirs": [ray_dir],
				}
				if estimate_center:
					var ec0 := _cluster_estimated_center(nc)
					nc["cx"] = ec0.x
					nc["cy"] = ec0.y
				decayed_clusters[clusters.size()] = true
				clusters.append(nc)
		if estimate_center and clusters.size() >= 2:
			_merge_overlapping_clusters(high_cov_hygiene)
		if estimate_center and _prune_and_cap_clusters(t_s):
			added_any = true
		if added_any:
			_version += 1

	func prune_ray_cleared(hits: Array, clear_threshold: int = 6, pose_in: Vector3 = Vector3(NAN, NAN, NAN)) -> int:
		if clusters.is_empty() or hits.is_empty():
			return 0
		var removed := 0
		var pose_valid := is_finite(pose_in.x) and is_finite(pose_in.y) and is_finite(pose_in.z)
		for h in hits:
			if not (h is Dictionary):
				continue
			var hit: Dictionary = h
			if bool(hit.get("dropped", false)):
				continue
			var r_in := float(hit.get("range_in", -1.0))
			if r_in <= 5.5:
				continue
			var orig := Vector2.ZERO
			var dir := Vector2.ZERO
			var ray_len := 0.0
			if pose_valid and hit.has("origin_local_in") and (hit["origin_local_in"] is Vector2) and hit.has("angle_local_rad"):
				orig = SensorSuite.to_world(pose_in, hit["origin_local_in"] as Vector2)
				var ang_c := pose_in.z + float(hit["angle_local_rad"])
				dir = Vector2(cos(ang_c), sin(ang_c))
				ray_len = r_in
			else:
				var orig_v: Variant = hit.get("origin_world_in", null)
				var end_v: Variant = hit.get("world_xy", null)
				if not (orig_v is Vector2) or not (end_v is Vector2):
					continue
				orig = orig_v
				var ray_vec: Vector2 = (end_v as Vector2) - orig
				ray_len = ray_vec.length()
				if ray_len <= 5.5:
					continue
				dir = ray_vec / ray_len
			for c in clusters:
				var rel := Vector2(float(c["cx"]), float(c["cy"])) - orig
				var along := rel.dot(dir)
				if along < 3.0 or along > ray_len - 2.5:
					continue
				var perp := absf(rel.cross(dir))
				if perp < 1.5:
					c["clear_hits"] = int(c.get("clear_hits", 0)) + 1
		var kept: Array[Dictionary] = []
		for c in clusters:
			if int(c.get("clear_hits", 0)) >= clear_threshold:
				removed += 1
			else:
				kept.append(c)
		if removed > 0:
			clusters = kept
			_version += 1
		return removed

	func _fit_cluster_obb(c: Dictionary) -> Dictionary:
		var cnt := int(c.get("count", 0))
		var raw_pts: Array = c.get("points", [])
		if cnt < OBB_MIN_HITS or raw_pts.size() < OBB_MIN_HITS:
			return {}
		var raw_weights: Array = _ensure_weight_array(c, raw_pts.size())
		var pts0: Array[Vector2] = []
		var w0: Array[float] = []
		var w_tot0 := 0.0
		var mu0 := Vector2.ZERO
		for i in range(raw_pts.size()):
			var pv: Variant = raw_pts[i]
			if not (pv is Vector2):
				continue
			var p: Vector2 = pv
			if not is_finite(p.x) or not is_finite(p.y):
				continue
			var wi := maxf(1e-4, float(raw_weights[i]))
			pts0.append(p)
			w0.append(wi)
			mu0 += p * wi
			w_tot0 += wi
		if pts0.size() < OBB_MIN_HITS or w_tot0 <= 1e-9:
			return {}
		mu0 /= w_tot0

		# Outlier gate (8.5 in)
		var pts: Array[Vector2] = []
		var weights: Array[float] = []
		var w_tot := 0.0
		var mu := Vector2.ZERO
		for i in range(pts0.size()):
			if pts0[i].distance_to(mu0) <= OUTLIER_GATE_IN:
				pts.append(pts0[i])
				weights.append(w0[i])
				mu += pts0[i] * w0[i]
				w_tot += w0[i]
		if pts.size() < OBB_MIN_HITS or w_tot <= 1e-9:
			return {}
		mu /= w_tot

		# Weighted 2x2 PCA covariance
		var cxx := 0.0
		var cyy := 0.0
		var cxy := 0.0
		for i in range(pts.size()):
			var d := pts[i] - mu
			var wi := weights[i]
			cxx += wi * d.x * d.x
			cyy += wi * d.y * d.y
			cxy += wi * d.x * d.y
		cxx /= w_tot
		cyy /= w_tot
		cxy /= w_tot

		var tr := cxx + cyy
		var diff := cxx - cyy
		var disc := sqrt(maxf(0.0, diff * diff + 4.0 * cxy * cxy))
		var lam1 := 0.5 * (tr + disc)
		var lam2 := maxf(0.0, 0.5 * (tr - disc))
		var eig_ratio := lam1 / maxf(lam2, 1e-6)
		if eig_ratio < OBB_MIN_EIG_RATIO:
			return {}

		var e1 := Vector2(1.0, 0.0)
		if disc > 1e-9:
			if absf(cxy) > 1e-9:
				e1 = Vector2(lam1 - cyy, cxy).normalized()
			else:
				e1 = Vector2(1.0, 0.0) if cxx >= cyy else Vector2(0.0, 1.0)
		var e2 := Vector2(-e1.y, e1.x)

		var u_pca_min := INF
		var u_pca_max := -INF
		var v_pca_min := INF
		var v_pca_max := -INF
		for p in pts:
			var d := p - mu
			var u := d.dot(e1)
			var v := d.dot(e2)
			u_pca_min = minf(u_pca_min, u)
			u_pca_max = maxf(u_pca_max, u)
			v_pca_min = minf(v_pca_min, v)
			v_pca_max = maxf(v_pca_max, v)
		var ortho_span := v_pca_max - v_pca_min

		# L-shape rectangle search over theta in [0, PI/2) minimizing edge closeness residual
		var best_theta := 0.0
		var best_cost := INF
		for step_i in range(18):
			var th := deg_to_rad(float(step_i) * 5.0)
			var cost := _obb_edge_cost(pts, weights, mu, th)
			if cost < best_cost:
				best_cost = cost
				best_theta = th
		var med_center := best_theta
		for sub_deg in range(-4, 5):
			var th := med_center + deg_to_rad(float(sub_deg))
			var cost := _obb_edge_cost(pts, weights, mu, th)
			if cost < best_cost:
				best_cost = cost
				best_theta = th
		var fine_center := best_theta
		for sub_q in range(-3, 4):
			var th := fine_center + deg_to_rad(float(sub_q) * 0.25)
			var cost := _obb_edge_cost(pts, weights, mu, th)
			if cost < best_cost:
				best_cost = cost
				best_theta = th

		var ax := Vector2(cos(best_theta), sin(best_theta))
		var ay := Vector2(-ax.y, ax.x)
		var u_min := INF
		var u_max := -INF
		var v_min := INF
		var v_max := -INF
		var us: Array[float] = []
		var vs: Array[float] = []
		for p in pts:
			var d := p - mu
			var u := d.dot(ax)
			var v := d.dot(ay)
			us.append(u)
			vs.append(v)
			u_min = minf(u_min, u)
			u_max = maxf(u_max, u)
			v_min = minf(v_min, v)
			v_max = maxf(v_max, v)

		var su := u_max - u_min
		var sv := v_max - v_min
		if minf(su, sv) < 1.2:
			return {}

		# Verify non-collinear multi-face / L-shape corner evidence
		var boundary_hits := 0
		var u0_vs: Array[float] = []
		var u1_vs: Array[float] = []
		var v0_us: Array[float] = []
		var v1_us: Array[float] = []
		for i in range(pts.size()):
			var du0 := us[i] - u_min
			var du1 := u_max - us[i]
			var dv0 := vs[i] - v_min
			var dv1 := v_max - vs[i]
			var d_edge := minf(minf(du0, du1), minf(dv0, dv1))
			if d_edge <= OBB_FACE_TOL_IN:
				boundary_hits += 1
			if du0 <= OBB_FACE_TOL_IN and du0 <= du1:
				u0_vs.append(vs[i])
			elif du1 <= OBB_FACE_TOL_IN and du1 < du0:
				u1_vs.append(vs[i])
			if dv0 <= OBB_FACE_TOL_IN and dv0 <= dv1:
				v0_us.append(us[i])
			elif dv1 <= OBB_FACE_TOL_IN and dv1 < dv0:
				v1_us.append(us[i])

		var boundary_frac := float(boundary_hits) / float(pts.size())
		if boundary_frac < 0.70:
			return {}

		var u_face_ok := _face_supported(u0_vs, 0.85) or _face_supported(u1_vs, 0.85)
		var v_face_ok := _face_supported(v0_us, 0.85) or _face_supported(v1_us, 0.85)
		if not (u_face_ok and v_face_ok):
			return {}
		if ortho_span < OBB_MIN_ORTHO_SPAN_IN and minf(su, sv) < OBB_MIN_ORTHO_SPAN_IN:
			return {}

		var obb_center := mu + ax * (0.5 * (u_min + u_max)) + ay * (0.5 * (v_min + v_max))
		var eff_len := su
		var eff_wid := sv
		var eff_yaw := best_theta
		var eff_ax := ax
		var eff_ay := ay
		if sv > su:
			eff_len = sv
			eff_wid = su
			eff_yaw = best_theta + PI * 0.5
			eff_ax = ay
			eff_ay = -ax
		eff_yaw = SensorSuite.wrap_angle(eff_yaw)
		if eff_yaw >= PI * 0.5:
			eff_yaw -= PI
			eff_ax = -eff_ax
			eff_ay = -eff_ay
		elif eff_yaw < -PI * 0.5:
			eff_yaw += PI
			eff_ax = -eff_ax
			eff_ay = -eff_ay

		# Anchor partial L-corner scans to minimum physical preset dimensions shifted away
		# from the incoming ToF rays so occluded backs of angled obstacles are never clipped,
		# while leaving full 5.0 x 4.2 in single-plush scans exact.
		var min_phys_len := minf(guide_length_in, 5.0)
		var min_phys_wid := minf(guide_width_in, 4.2)
		if guide_length_in >= 8.0 and maxf(eff_len, eff_wid) > 5.8:
			min_phys_len = minf(guide_length_in, 8.55)
			min_phys_wid = minf(guide_width_in, 8.2)
		var ray_vec := Vector2(float(c.get("dir_sx", 0.0)), float(c.get("dir_sy", 0.0)))
		var has_ray := ray_vec.length_squared() > 1e-6
		var ray_u := ray_vec.normalized() if has_ray else Vector2.ZERO
		if eff_len < min_phys_len:
			var du := min_phys_len - eff_len
			if has_ray:
				var sign_u := 1.0 if ray_u.dot(eff_ax) >= 0.0 else -1.0
				obb_center += eff_ax * (0.5 * du * sign_u)
			eff_len = min_phys_len
		if eff_wid < min_phys_wid:
			var dv := min_phys_wid - eff_wid
			if has_ray:
				var sign_v := 1.0 if ray_u.dot(eff_ay) >= 0.0 else -1.0
				obb_center += eff_ay * (0.5 * dv * sign_v)
			eff_wid = min_phys_wid

		return {
			"cx": obb_center.x,
			"cy": obb_center.y,
			"yaw_rad": eff_yaw,
			"length_in": maxf(1.4, eff_len),
			"width_in": maxf(1.4, eff_wid),
		}

	static func _face_supported(coords: Array[float], min_span: float) -> bool:
		if coords.size() < 2:
			return false
		var cmin := INF
		var cmax := -INF
		for v in coords:
			cmin = minf(cmin, v)
			cmax = maxf(cmax, v)
		return (cmax - cmin) >= min_span

	static func _obb_edge_cost(pts: Array[Vector2], weights: Array[float], mu: Vector2, theta: float) -> float:
		var ax_x := cos(theta)
		var ax_y := sin(theta)
		var ay_x := -ax_y
		var ay_y := ax_x
		var u_min := INF
		var u_max := -INF
		var v_min := INF
		var v_max := -INF
		var n := pts.size()
		for i in range(n):
			var p: Vector2 = pts[i]
			var dx := p.x - mu.x
			var dy := p.y - mu.y
			var u := dx * ax_x + dy * ax_y
			var v := dx * ay_x + dy * ay_y
			if u < u_min: u_min = u
			if u > u_max: u_max = u
			if v < v_min: v_min = v
			if v > v_max: v_max = v
		var cost := 0.0
		for i in range(n):
			var p: Vector2 = pts[i]
			var dx := p.x - mu.x
			var dy := p.y - mu.y
			var u := dx * ax_x + dy * ax_y
			var v := dx * ay_x + dy * ay_y
			var du := minf(u - u_min, u_max - u)
			var dv := minf(v - v_min, v_max - v)
			var d_edge := du if du < dv else dv
			cost += weights[i] * d_edge * d_edge
		var area := (u_max - u_min) * (v_max - v_min)
		return cost + 1e-3 * area

	func vehicles(inflate_in: float = 0.0) -> Array[Dictionary]:
		var eff_inflate := maxf(0.0, inflate_in) if is_finite(inflate_in) else 0.0
		if _cached_veh_ver == _version and _cached_veh_inflate == eff_inflate:
			return _cached_veh_list
		var out: Array[Dictionary] = []
		for idx in range(clusters.size()):
			var c: Dictionary = clusters[idx]
			var cnt := int(c.get("count", 0))
			if cnt < min_hits:
				continue
			var pts: Array = c.get("points", [])
			var obb: Dictionary
			var has_cache := c.has("_obb_cache")
			var dirty := bool(c.get("_obb_dirty", true))
			var reuse_cache := has_cache and (not dirty)
			if has_cache and dirty and _last_add_t_s >= 0.0 and c.has("_obb_fit_t_s"):
				var dt_obb := _last_add_t_s - float(c["_obb_fit_t_s"])
				if dt_obb >= 0.0 and dt_obb < 0.025 and pts.size() >= MAX_TRACK_POINTS and not (c["_obb_cache"] as Dictionary).is_empty():
					var d_bbox := maxf(
						maxf(absf(float(c.get("min_x", 0.0)) - float(c.get("_obb_fit_min_x", 0.0))), absf(float(c.get("max_x", 0.0)) - float(c.get("_obb_fit_max_x", 0.0)))),
						maxf(absf(float(c.get("min_y", 0.0)) - float(c.get("_obb_fit_min_y", 0.0))), absf(float(c.get("max_y", 0.0)) - float(c.get("_obb_fit_max_y", 0.0))))
					)
					var d_c := hypot_v(Vector2(float(c.get("cx", 0.0)) - float(c.get("_obb_fit_cx", 0.0)), float(c.get("cy", 0.0)) - float(c.get("_obb_fit_cy", 0.0))))
					if d_bbox <= 0.005 and d_c <= 0.025:
						reuse_cache = true
			if reuse_cache:
				obb = c["_obb_cache"]
			else:
				obb = _fit_cluster_obb(c)
				c["_obb_cache"] = obb
				c["_obb_cached_cnt"] = cnt
				c["_obb_dirty"] = false
				if _last_add_t_s >= 0.0:
					c["_obb_fit_t_s"] = _last_add_t_s
				c["_obb_fit_min_x"] = float(c.get("min_x", 0.0))
				c["_obb_fit_max_x"] = float(c.get("max_x", 0.0))
				c["_obb_fit_min_y"] = float(c.get("min_y", 0.0))
				c["_obb_fit_max_y"] = float(c.get("max_y", 0.0))
				c["_obb_fit_cx"] = float(c.get("cx", 0.0))
				c["_obb_fit_cy"] = float(c.get("cy", 0.0))
			var obb_fitted := not obb.is_empty()
			var cx := snappedf(float(obb["cx"]) if obb_fitted else float(c["cx"]), 0.01)
			var cy := snappedf(float(obb["cy"]) if obb_fitted else float(c["cy"]), 0.01)
			var yaw := snappedf(float(obb["yaw_rad"]), 0.0001) if obb_fitted else 0.0
			var base_len := snappedf(float(obb["length_in"]), 0.01) if obb_fitted else guide_length_in
			var base_wid := snappedf(float(obb["width_in"]), 0.01) if obb_fitted else guide_width_in
			var eff_len := base_len + 2.0 * eff_inflate
			var eff_wid := base_wid + 2.0 * eff_inflate
			out.append({
				"id": "vmap_%d" % idx,
				"cx_in": cx,
				"cy_in": cy,
				"cx": cx,
				"cy": cy,
				"yaw_rad": yaw,
				"yaw": yaw,
				"side": "low" if cy < centre_y_in else "high",
				"hits": cnt,
				"seen_extent_in": snappedf(_extent_in(pts), 0.01),
				"assumed_depth_in": eff_len,
				"length_in": eff_len,
				"width_in": eff_wid,
				"inflate_in": eff_inflate,
				"obb_fitted": obb_fitted,
			})
		_cached_veh_ver = _version
		_cached_veh_inflate = eff_inflate
		_cached_veh_list = out
		return out

	static func hypot_v(v: Vector2) -> float:
		return v.length()

	static func _extent_in(points: Array) -> float:
		if points.size() < 2:
			return 0.0
		var min_x := INF
		var max_x := -INF
		var min_y := INF
		var max_y := -INF
		for item in points:
			var p: Vector2 = item
			min_x = minf(min_x, p.x)
			max_x = maxf(max_x, p.x)
			min_y = minf(min_y, p.y)
			max_y = maxf(max_y, p.y)
		return maxf(max_x - min_x, max_y - min_y)


static func wrap_angle(angle_rad: float) -> float:
	if not is_finite(angle_rad):
		return 0.0
	return atan2(sin(angle_rad), cos(angle_rad))


static func to_world(pose_in: Vector3, local_offset_in: Vector2) -> Vector2:
	var c := cos(pose_in.z)
	var s := sin(pose_in.z)
	return Vector2(
		pose_in.x + local_offset_in.x * c - local_offset_in.y * s,
		pose_in.y + local_offset_in.x * s + local_offset_in.y * c
	)


static func to_local(pose_in: Vector3, world_pt_in: Vector2) -> Vector2:
	var c := cos(-pose_in.z)
	var s := sin(-pose_in.z)
	var dx := world_pt_in.x - pose_in.x
	var dy := world_pt_in.y - pose_in.y
	return Vector2(c * dx - s * dy, s * dx + c * dy)


static func axis_rect_polygon(x0: float, y0: float, x1: float, y1: float) -> PackedVector2Array:
	return PackedVector2Array([
		Vector2(x0, y0),
		Vector2(x1, y0),
		Vector2(x1, y1),
		Vector2(x0, y1),
	])


static func regular_polygon(cx: float, cy: float, radius: float, sides: int = 24) -> PackedVector2Array:
	var n := maxi(3, sides)
	var r := radius / cos(PI / float(n))
	var pts := PackedVector2Array()
	for k in range(n):
		var a := TAU * float(k) / float(n)
		pts.append(Vector2(cx + r * cos(a), cy + r * sin(a)))
	return pts


static func barrier_to_polygon(barrier: Dictionary) -> PackedVector2Array:
	var x0 := float(barrier.get("x0", 0.0))
	var y0 := float(barrier.get("y0", 0.0))
	var x1 := float(barrier.get("x1", 0.0))
	var y1 := float(barrier.get("y1", 0.0))
	var dyaw := float(barrier.get("dyaw_rad", 0.0))
	if absf(dyaw) >= 1e-12:
		var ax0 := minf(x0, x1)
		var ax1 := maxf(x0, x1)
		var ay0 := minf(y0, y1)
		var ay1 := maxf(y0, y1)
		return RulesetWorld.obstacle_footprint(ax1 - ax0, ay1 - ay0, 0.5 * (ax0 + ax1), 0.5 * (ay0 + ay1), dyaw)
	return axis_rect_polygon(x0, y0, x1, y1)


static func compute_cov_clearance_inflate_in(ekf_cov_xy_trace: float) -> float:
	if not is_finite(ekf_cov_xy_trace):
		return 0.0
	return clampf(sqrt(maxf(0.0, ekf_cov_xy_trace)), 0.0, 2.5)


static func obstacle_to_polygon(obs: Variant, inflate_in: float = 0.0) -> PackedVector2Array:
	var eff_inflate := maxf(0.0, inflate_in) if is_finite(inflate_in) else 0.0
	if obs is PackedVector2Array:
		var poly_in: PackedVector2Array = obs
		if eff_inflate <= 0.0 or poly_in.size() < 3:
			return poly_in
		return _inflate_polygon(poly_in, eff_inflate)
	if obs is Array:
		var pts := PackedVector2Array()
		for item in obs:
			if item is Vector2:
				pts.append(item)
			elif item is Array and item.size() >= 2:
				pts.append(Vector2(float(item[0]), float(item[1])))
		if eff_inflate <= 0.0 or pts.size() < 3:
			return pts
		return _inflate_polygon(pts, eff_inflate)
	if obs is Dictionary:
		var d: Dictionary = obs
		var cx := float(d.get("cx_in", d.get("cx", 0.0)))
		var cy := float(d.get("cy_in", d.get("cy", 0.0)))
		if d.has("x0") and d.has("y0") and d.has("x1") and d.has("y1"):
			return axis_rect_polygon(
				float(d["x0"]) - eff_inflate,
				float(d["y0"]) - eff_inflate,
				float(d["x1"]) + eff_inflate,
				float(d["y1"]) + eff_inflate
			)
		if str(d.get("kind", "")) == "human_disc" or (d.has("radius_in") and float(d.get("radius_in", 0.0)) > 0.0):
			var r := float(d.get("radius_in", 5.0)) + eff_inflate
			return regular_polygon(cx, cy, r, 24)
		var yaw := float(d.get("yaw_rad", d.get("yaw", 0.0)))
		var len_in := float(d.get("length_in", 8.55)) + 2.0 * eff_inflate
		var wid_in := float(d.get("width_in", 8.2)) + 2.0 * eff_inflate
		return RulesetWorld.obstacle_footprint(len_in, wid_in, cx, cy, yaw)
	return PackedVector2Array()


static func _inflate_polygon(poly: PackedVector2Array, inflate_in: float) -> PackedVector2Array:
	var n := poly.size()
	if n < 3 or inflate_in <= 0.0:
		return poly
	var c := Vector2.ZERO
	for p in poly:
		c += p
	c /= float(n)
	var out := PackedVector2Array()
	for p in poly:
		var dv := p - c
		var dl := dv.length()
		out.append(p + (dv / dl) * inflate_in if dl > 1e-6 else p)
	return out


static func barriers_to_polygons(barriers_in: Array) -> Array[PackedVector2Array]:
	var polys: Array[PackedVector2Array] = []
	for b in barriers_in:
		if b is Dictionary:
			polys.append(barrier_to_polygon(b))
		elif b is PackedVector2Array:
			polys.append(b)
	return polys


static func obstacles_to_polygons(obstacles: Array, inflate_in: float = 0.0) -> Array[PackedVector2Array]:
	var polys: Array[PackedVector2Array] = []
	for obs in obstacles:
		var poly := obstacle_to_polygon(obs, inflate_in)
		if poly.size() >= 3:
			polys.append(poly)
	return polys


static func ray_cast_polygons(
	origin: Vector2,
	angle_rad: float,
	polygons: Array[PackedVector2Array],
	max_range_in: float = MAX_RANGE_IN
) -> float:
	if not is_finite(origin.x) or not is_finite(origin.y) or not is_finite(angle_rad):
		return -1.0
	var dx := cos(angle_rad)
	var dy := sin(angle_rad)
	var best := INF
	for poly in polygons:
		var n := poly.size()
		if n < 2:
			continue
		for i in range(n):
			var a := poly[i]
			var b := poly[(i + 1) % n]
			var ex := b.x - a.x
			var ey := b.y - a.y
			var den := dx * ey - dy * ex
			if absf(den) < 1e-12:
				continue
			var t := ((a.x - origin.x) * ey - (a.y - origin.y) * ex) / den
			var u := ((a.x - origin.x) * dy - (a.y - origin.y) * dx) / den
			if t >= 0.0 and u >= 0.0 and u <= 1.0 and t < best:
				best = t
	if is_inf(best) or best > max_range_in:
		return -1.0
	return best


static func build_barrier_slabs(barriers_in: Array) -> Dictionary:
	var aabbs := PackedFloat64Array()
	var segs := PackedFloat64Array()
	for b in barriers_in:
		if b is Dictionary:
			var bd := b as Dictionary
			var x0 := float(bd.get("x0", 0.0))
			var y0 := float(bd.get("y0", 0.0))
			var x1 := float(bd.get("x1", 0.0))
			var y1 := float(bd.get("y1", 0.0))
			var dyaw := float(bd.get("dyaw_rad", 0.0))
			var ax0 := minf(x0, x1)
			var ax1 := maxf(x0, x1)
			var ay0 := minf(y0, y1)
			var ay1 := maxf(y0, y1)
			if absf(dyaw) < 1e-12:
				aabbs.append(ax0)
				aabbs.append(ay0)
				aabbs.append(ax1)
				aabbs.append(ay1)
			else:
				var poly := barrier_to_polygon(bd)
				var pn := poly.size()
				for i in range(pn):
					var p0 := poly[i]
					var p1 := poly[(i + 1) % pn]
					segs.append(p0.x); segs.append(p0.y); segs.append(p1.x); segs.append(p1.y)
		elif b is PackedVector2Array:
			var poly := b as PackedVector2Array
			var pn := poly.size()
			for i in range(pn):
				var p0 := poly[i]
				var p1 := poly[(i + 1) % pn]
				segs.append(p0.x); segs.append(p0.y); segs.append(p1.x); segs.append(p1.y)
	return {"aabbs": aabbs, "segs": segs}


static func ray_cast_barrier_slabs(
	ox: float,
	oy: float,
	ux: float,
	uy: float,
	aabbs: PackedFloat64Array,
	segs: PackedFloat64Array,
	max_range_in: float = MAX_RANGE_IN
) -> float:
	if not is_finite(ox) or not is_finite(oy) or not is_finite(ux) or not is_finite(uy):
		return -1.0
	var best := INF
	var ux_small := absf(ux) < 1e-12
	var uy_small := absf(uy) < 1e-12
	var inv_x := 0.0 if ux_small else (1.0 / ux)
	var inv_y := 0.0 if uy_small else (1.0 / uy)
	var n_aabb := aabbs.size()
	var i := 0
	while i < n_aabb:
		var ax0 := aabbs[i]
		var ay0 := aabbs[i + 1]
		var ax1 := aabbs[i + 2]
		var ay1 := aabbs[i + 3]
		i += 4
		var tx_min := -INF
		var tx_max := INF
		if ux_small:
			if ox < ax0 or ox > ax1:
				continue
		else:
			var t1 := (ax0 - ox) * inv_x
			var t2 := (ax1 - ox) * inv_x
			if t1 <= t2:
				tx_min = t1; tx_max = t2
			else:
				tx_min = t2; tx_max = t1
		var ty_min := -INF
		var ty_max := INF
		if uy_small:
			if oy < ay0 or oy > ay1:
				continue
		else:
			var t1y := (ay0 - oy) * inv_y
			var t2y := (ay1 - oy) * inv_y
			if t1y <= t2y:
				ty_min = t1y; ty_max = t2y
			else:
				ty_min = t2y; ty_max = t1y
		var t_enter := tx_min if tx_min > ty_min else ty_min
		var t_exit := tx_max if tx_max < ty_max else ty_max
		if t_exit < 0.0 or t_enter > t_exit:
			continue
		var t_hit := t_enter if t_enter >= 0.0 else t_exit
		if t_hit >= 0.0 and t_hit < best:
			best = t_hit
	var n_seg := segs.size()
	var j := 0
	while j < n_seg:
		var ax := segs[j]
		var ay := segs[j + 1]
		var bx := segs[j + 2]
		var by := segs[j + 3]
		j += 4
		var ex := bx - ax
		var ey := by - ay
		var den := ux * ey - uy * ex
		if absf(den) < 1e-12:
			continue
		var inv_den := 1.0 / den
		var dx0 := ax - ox
		var dy0 := ay - oy
		var t := (dx0 * ey - dy0 * ex) * inv_den
		if t < 0.0 or t >= best:
			continue
		var u_seg := (dx0 * uy - dy0 * ux) * inv_den
		if u_seg >= 0.0 and u_seg <= 1.0:
			best = t
	if is_inf(best) or best > max_range_in:
		return -1.0
	return best


static func ray_cast_barriers(
	origin: Vector2,
	angle_rad: float,
	barriers_in: Array,
	max_range_in: float = MAX_RANGE_IN
) -> float:
	return ray_cast_polygons(origin, angle_rad, barriers_to_polygons(barriers_in), max_range_in)


static func segment_distance(p: Vector2, a: Vector2, b: Vector2) -> float:
	var ab := b - a
	var len_sq := ab.length_squared()
	if len_sq <= 1e-12:
		return p.distance_to(a)
	var t := clampf((p - a).dot(ab) / len_sq, 0.0, 1.0)
	return p.distance_to(a + t * ab)


static func ring_distance(p: Vector2, ring: PackedVector2Array) -> float:
	var n := ring.size()
	if n == 0:
		return INF
	var best := INF
	for i in range(n):
		best = minf(best, segment_distance(p, ring[i], ring[(i + 1) % n]))
	return best


static func outward_normal(p: Vector2, ring: PackedVector2Array) -> Vector2:
	var n := ring.size()
	if n < 2:
		return Vector2.UP
	var best_idx := 0
	var best_d := INF
	var cx := 0.0
	var cy := 0.0
	for i in range(n):
		cx += ring[i].x
		cy += ring[i].y
		var d := segment_distance(p, ring[i], ring[(i + 1) % n])
		if d < best_d:
			best_d = d
			best_idx = i
	cx /= float(n)
	cy /= float(n)
	var a := ring[best_idx]
	var b := ring[(best_idx + 1) % n]
	var nx := b.y - a.y
	var ny := a.x - b.x
	var length := hypot(nx, ny)
	if length <= 1e-12:
		return Vector2.UP
	var away := 1.0 if (nx * (a.x - cx) + ny * (a.y - cy)) > 0.0 else -1.0
	return Vector2(away * nx / length, away * ny / length)


static func hypot(x: float, y: float) -> float:
	return sqrt(x * x + y * y)


static func point_in_convex(p: Vector2, poly: PackedVector2Array) -> bool:
	var n := poly.size()
	if n < 3:
		return false
	var sign := 0
	for i in range(n):
		var p0 := poly[i]
		var p1 := poly[(i + 1) % n]
		var c := (p1.x - p0.x) * (p.y - p0.y) - (p1.y - p0.y) * (p.x - p0.x)
		if absf(c) > 1e-12:
			var s := 1 if c > 0.0 else -1
			if sign != 0 and s != sign:
				return false
			sign = s
	return true


static func band_white(p: Vector2, outer_ring: PackedVector2Array, inner_ring: PackedVector2Array) -> bool:
	return point_in_convex(p, outer_ring) and not point_in_convex(p, inner_ring)


static func band_rings_from_catalog(catalog: ArenaCatalog) -> Dictionary:
	var outer_arr: Array = DEFAULT_OUTER_RING
	var inner_arr: Array = DEFAULT_INNER_RING
	if catalog != null and catalog.is_valid():
		var field := catalog.get_field()
		var features: Dictionary = field.get("features", {})
		var tm: Dictionary = features.get("track_marking", {})
		if tm.has("outer_ring") and tm.has("inner_ring"):
			outer_arr = tm["outer_ring"]
			inner_arr = tm["inner_ring"]
	var outer := PackedVector2Array()
	for pt in outer_arr:
		outer.append(Vector2(float(pt[0]), float(pt[1])))
	var inner := PackedVector2Array()
	for pt in inner_arr:
		inner.append(Vector2(float(pt[0]), float(pt[1])))
	return {"outer": outer, "inner": inner}


static func reflectance_read(
	pose_in: Vector3,
	outer_ring: PackedVector2Array,
	inner_ring: PackedVector2Array,
	chassis_length_in: float = 10.0,
	chassis_width_in: float = 10.0,
	chassis_shape: String = "square"
) -> Array[bool]:
	var out: Array[bool] = []
	var c := cos(pose_in.z)
	var s := sin(pose_in.z)
	var px := pose_in.x
	var py := pose_in.y
	var offsets := get_reflectance_offsets(chassis_length_in, chassis_width_in, chassis_shape)
	for offset in offsets:
		var wp := Vector2(px + offset.x * c - offset.y * s, py + offset.x * s + offset.y * c)
		out.append(band_white(wp, outer_ring, inner_ring))
	return out


static func robot_footprint(pose_in: Vector3, body_shape: String, width_in: float, length_in: float) -> PackedVector2Array:
	if body_shape == "round":
		return regular_polygon(pose_in.x, pose_in.y, 0.5 * width_in, 24)
	return RulesetWorld.obstacle_footprint(length_in, width_in, pose_in.x, pose_in.y, pose_in.z)


static func circle_polygon_distance(cx: float, cy: float, radius: float, poly: PackedVector2Array) -> float:
	var n := poly.size()
	if n < 3:
		return INF
	var inside := true
	var best := INF
	var center := Vector2(cx, cy)
	for i in range(n):
		var a := poly[i]
		var b := poly[(i + 1) % n]
		var dx := b.x - a.x
		var dy := b.y - a.y
		var cross := dx * (cy - a.y) - dy * (cx - a.x)
		if cross < 0.0:
			inside = false
		best = minf(best, segment_distance(center, a, b))
	if inside:
		return -best - radius
	return best - radius


static func polygon_separation(a: PackedVector2Array, b: PackedVector2Array) -> float:
	var na := a.size()
	var nb := b.size()
	if na < 3 or nb < 3:
		return INF
	var best := -INF
	for pass_idx in range(2):
		var src := a if pass_idx == 0 else b
		var ns := na if pass_idx == 0 else nb
		for i in range(ns):
			var p0 := src[i]
			var p1 := src[(i + 1) % ns]
			var ex := p1.x - p0.x
			var ey := p1.y - p0.y
			var len_sq := ex * ex + ey * ey
			if len_sq <= 1e-24:
				continue
			var inv_len := 1.0 / sqrt(len_sq)
			var ax_x := -ey * inv_len
			var ax_y := ex * inv_len
			var a0 := INF
			var a1 := -INF
			for k in range(na):
				var pa := a[k]
				var proj := pa.x * ax_x + pa.y * ax_y
				if proj < a0: a0 = proj
				if proj > a1: a1 = proj
			var b0 := INF
			var b1 := -INF
			for k in range(nb):
				var pb := b[k]
				var proj := pb.x * ax_x + pb.y * ax_y
				if proj < b0: b0 = proj
				if proj > b1: b1 = proj
			var gap := maxf(b0 - a1, a0 - b1)
			if gap > best:
				best = gap
	return best


static func overlap_fraction(poly: PackedVector2Array, box: Dictionary) -> float:
	if poly.size() < 3:
		return 0.0
	var x0 := float(box.get("x0", 0.0))
	var y0 := float(box.get("y0", 0.0))
	var x1 := float(box.get("x1", 0.0))
	var y1 := float(box.get("y1", 0.0))
	var total := _poly_area(poly)
	if total <= 1e-9:
		return 0.0

	var pts: Array[Vector2] = []
	for p in poly:
		pts.append(p)

	for edge in [
		[0, x0, false],
		[0, x1, true],
		[1, y0, false],
		[1, y1, true],
	]:
		if pts.is_empty():
			break
		var axis := int(edge[0])
		var bound := float(edge[1])
		var keep_below := bool(edge[2])
		var clipped: Array[Vector2] = []
		var n := pts.size()
		for i in range(n):
			var cur := pts[i]
			var prev := pts[(i - 1 + n) % n]
			var cur_val := cur.x if axis == 0 else cur.y
			var prev_val := prev.x if axis == 0 else prev.y
			var cur_in := (cur_val <= bound) if keep_below else (cur_val >= bound)
			var prev_in := (prev_val <= bound) if keep_below else (prev_val >= bound)
			if cur_in:
				if not prev_in:
					clipped.append(_clip_intersect(prev, cur, axis, bound))
				clipped.append(cur)
			elif prev_in:
				clipped.append(_clip_intersect(prev, cur, axis, bound))
		pts = clipped

	if pts.size() < 3:
		return 0.0
	return _poly_area_arr(pts) / total


static func _clip_intersect(p: Vector2, q: Vector2, axis: int, bound: float) -> Vector2:
	var pv := p.x if axis == 0 else p.y
	var qv := q.x if axis == 0 else q.y
	var denom := qv - pv
	if absf(denom) < 1e-12:
		return p
	var t := (bound - pv) / denom
	return p + t * (q - p)


static func _poly_area(pts: PackedVector2Array) -> float:
	var n := pts.size()
	if n < 3:
		return 0.0
	var acc := 0.0
	for i in range(n):
		var prev := pts[(i - 1 + n) % n]
		var cur := pts[i]
		acc += prev.x * cur.y - cur.x * prev.y
	return absf(acc) * 0.5


static func _poly_area_arr(pts: Array[Vector2]) -> float:
	var n := pts.size()
	if n < 3:
		return 0.0
	var acc := 0.0
	for i in range(n):
		var prev := pts[(i - 1 + n) % n]
		var cur := pts[i]
		acc += prev.x * cur.y - cur.x * prev.y
	return absf(acc) * 0.5


static func _scale_sensor_origin(
	fwd_in: float,
	lat_in: float,
	chassis_length_in: float,
	chassis_width_in: float,
	chassis_shape: String,
	round_margin_in: float = 0.0
) -> Vector2:
	var eff_l := chassis_length_in if (is_finite(chassis_length_in) and chassis_length_in > 0.0) else 10.0
	var eff_w := chassis_width_in if (is_finite(chassis_width_in) and chassis_width_in > 0.0) else 10.0
	if eff_l >= 9.95 and eff_w >= 9.95:
		return Vector2(fwd_in, lat_in)
	var sx := clampf(eff_l / 10.0, 0.4, 1.0)
	var sy := clampf(eff_w / 10.0, 0.4, 1.0)
	var x_out := fwd_in * sx
	var y_out := lat_in * sy
	if chassis_shape == "round":
		var r_max := maxf(0.5, 0.5 * minf(eff_l, eff_w) - round_margin_in)
		var r_cur := hypot(x_out, y_out)
		if r_cur > r_max and r_cur > 1e-9:
			var k := r_max / r_cur
			x_out *= k
			y_out *= k
	return Vector2(x_out, y_out)


static func get_camera_forward_in(chassis_length_in: float = 10.0) -> float:
	var eff_len := chassis_length_in if (is_finite(chassis_length_in) and chassis_length_in > 0.0) else 10.0
	if eff_len >= 9.95:
		return CAMERA_FORWARD_IN
	return clampf(0.5 * eff_len - (0.012 / RobotConfig.IN_TO_M), 1.5, CAMERA_FORWARD_IN)


static func get_tof_rays(
	suite_id: String,
	chassis_length_in: float = 10.0,
	chassis_width_in: float = 10.0,
	chassis_shape: String = "square"
) -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	if suite_id == "reflectance_and_cam_only":
		return out
	var source: Array = VEHICLE_RAYS_9 if suite_id == "tof_9ray_wide_plus_cam" else VEHICLE_RAYS_5
	for item in source:
		var d: Dictionary = (item as Dictionary).duplicate()
		var sc := _scale_sensor_origin(float(d["forward_in"]), float(d["lateral_in"]), chassis_length_in, chassis_width_in, chassis_shape)
		d["forward_in"] = sc.x
		d["lateral_in"] = sc.y
		out.append(d)
	return out


static func get_ekf_wall_rays(
	chassis_length_in: float = 10.0,
	chassis_width_in: float = 10.0,
	chassis_shape: String = "square"
) -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	for item in EKF_WALL_RAYS:
		var d: Dictionary = (item as Dictionary).duplicate()
		var sc := _scale_sensor_origin(float(d["forward_in"]), float(d["lateral_in"]), chassis_length_in, chassis_width_in, chassis_shape)
		d["forward_in"] = sc.x
		d["lateral_in"] = sc.y
		out.append(d)
	return out


static func get_reflectance_offsets(
	chassis_length_in: float = 10.0,
	chassis_width_in: float = 10.0,
	chassis_shape: String = "square"
) -> Array[Vector2]:
	var eff_l := chassis_length_in if (is_finite(chassis_length_in) and chassis_length_in > 0.0) else 10.0
	var eff_w := chassis_width_in if (is_finite(chassis_width_in) and chassis_width_in > 0.0) else 10.0
	if eff_l >= 9.95 and eff_w >= 9.95:
		return REFLECTANCE_OFFSETS.duplicate()
	var out: Array[Vector2] = []
	for offset in REFLECTANCE_OFFSETS:
		out.append(_scale_sensor_origin(offset.x, offset.y, eff_l, eff_w, chassis_shape, 0.05))
	return out


static func sample_pocket_sensor(
	tire_locals_m: Array[Vector3],
	lift_m: float,
	pocket_x_m: float,
	rng: RandomNumberGenerator = null,
	noise_mm: float = 0.0,
	dropout: float = 0.0
) -> Dictionary:
	# Physical VL53L4CD short-range ToF + cross-throat break-beam mounted on LiftCarriage backstop.
	# Zero color/identity oracle: senses ANY tire intersecting the fork throat at carriage height.
	var backstop_x := pocket_x_m - 0.044
	var sensor_y := lift_m + 0.002 + 0.018
	var best_mm := INF
	for lp in tire_locals_m:
		if absf(lp.y - sensor_y) > 0.0175:
			continue
		if absf(lp.z) > 0.044:
			continue
		var raw_mm := ((lp.x - ArenaBuilder.TIRE_RADIUS_M) - backstop_x) * 1000.0
		if raw_mm < -8.0 or raw_mm > POCKET_SENSOR_MAX_RANGE_MM:
			continue
		best_mm = minf(best_mm, maxf(0.0, raw_mm))
	if is_inf(best_mm):
		return {"detected": false, "range_mm": -1.0, "seated": false, "dropped": false}
	if rng != null and dropout > 0.0 and rng.randf() < dropout:
		return {"detected": false, "range_mm": -1.0, "seated": false, "dropped": true}
	var meas_mm := best_mm
	if rng != null and noise_mm > 0.0:
		meas_mm = clampf(best_mm + rng.randfn(0.0, noise_mm), 0.0, POCKET_SENSOR_MAX_RANGE_MM)
	return {
		"detected": true,
		"range_mm": snappedf(meas_mm, 0.1),
		"seated": meas_mm <= POCKET_SENSOR_SEATED_MM,
		"dropped": false,
	}


static func classify_tof_hit(reading_in: float, expected_in: float, gate_in: float = VEHICLE_GATE_IN) -> bool:
	if not is_finite(reading_in) or reading_in < 0.0:
		return false
	if not is_finite(expected_in) or expected_in < 0.0:
		return true
	return reading_in < expected_in - gate_in


static func scan_tof(
	pose_in: Vector3,
	world: RulesetWorld,
	obstacles: Array,
	suite_id: String,
	rng: RandomNumberGenerator,
	noise_in: float = -1.0,
	dropout: float = -1.0,
	max_range_in: float = MAX_RANGE_IN,
	gate_in: float = VEHICLE_GATE_IN,
	precomputed_obs_polys: Array[PackedVector2Array] = [],
	use_precomputed_obs_polys: bool = false,
	chassis_length_in: float = 10.0,
	chassis_width_in: float = 10.0,
	chassis_shape: String = "square"
) -> Array[Dictionary]:
	var rays := get_tof_rays(suite_id, chassis_length_in, chassis_width_in, chassis_shape)
	var results: Array[Dictionary] = []
	if rays.is_empty():
		return results

	var nom_slabs: Dictionary = world.get_nominal_barrier_slabs() if world != null else {}
	var phys_slabs: Dictionary = world.get_physical_barrier_slabs() if world != null else nom_slabs
	var nom_aabbs: PackedFloat64Array = nom_slabs.get("aabbs", PackedFloat64Array())
	var nom_segs: PackedFloat64Array = nom_slabs.get("segs", PackedFloat64Array())
	var phys_aabbs: PackedFloat64Array = phys_slabs.get("aabbs", nom_aabbs)
	var phys_segs: PackedFloat64Array = phys_slabs.get("segs", nom_segs)
	var has_nom_slabs := not nom_aabbs.is_empty() or not nom_segs.is_empty()
	var g02_differs := (world != null and world.g02_tolerance_in > 0.0)
	var obs_polys := precomputed_obs_polys if use_precomputed_obs_polys else obstacles_to_polygons(obstacles)
	var has_obs := not obs_polys.is_empty()

	var eff_noise := noise_in if noise_in >= 0.0 else (TOF_NOISE_IN if rng != null else 0.0)
	var eff_dropout := dropout if dropout >= 0.0 else (TOF_DROPOUT if rng != null else 0.0)
	var pose_c := cos(pose_in.z)
	var pose_s := sin(pose_in.z)

	for r in rays:
		var idx := int(r["index"])
		var local_origin := Vector2(float(r["forward_in"]), float(r["lateral_in"]))
		var angle_local := float(r["angle_rad"])
		var origin := Vector2(
			pose_in.x + local_origin.x * pose_c - local_origin.y * pose_s,
			pose_in.y + local_origin.x * pose_s + local_origin.y * pose_c
		)
		var angle_world := pose_in.z + angle_local

		if rng != null and eff_dropout > 0.0 and rng.randf() < eff_dropout:
			results.append({
				"ray": idx,
				"origin_local_in": local_origin,
				"angle_local_rad": angle_local,
				"origin_world_in": origin,
				"range_in": -1.0,
				"expected_in": -1.0,
				"world_xy": origin,
				"is_vehicle": false,
				"dropped": true,
			})
			continue

		var ux := cos(angle_world)
		var uy := sin(angle_world)
		var expected := ray_cast_barrier_slabs(origin.x, origin.y, ux, uy, nom_aabbs, nom_segs, max_range_in) if has_nom_slabs else -1.0
		var d_wall := (ray_cast_barrier_slabs(origin.x, origin.y, ux, uy, phys_aabbs, phys_segs, max_range_in) if has_nom_slabs else -1.0) if g02_differs else expected
		var d := d_wall
		if has_obs:
			var obs_limit := d_wall if d_wall >= 0.0 else max_range_in
			var d_obs := ray_cast_polygons(origin, angle_world, obs_polys, obs_limit)
			if d_obs >= 0.0 and (d < 0.0 or d_obs < d):
				d = d_obs
		if d < 0.0:
			results.append({
				"ray": idx,
				"origin_local_in": local_origin,
				"angle_local_rad": angle_local,
				"origin_world_in": origin,
				"range_in": -1.0,
				"expected_in": -1.0 if expected < 0.0 else snappedf(expected, 0.001),
				"world_xy": origin,
				"is_vehicle": false,
				"dropped": true,
			})
			continue

		var measured := d
		if rng != null and eff_noise > 0.0:
			measured = maxf(0.0, d + rng.randfn(0.0, eff_noise))
		var world_hit := Vector2(origin.x + measured * cos(angle_world), origin.y + measured * sin(angle_world))
		var exp_out := -1.0 if expected < 0.0 else snappedf(expected, 0.001)
		results.append({
			"ray": idx,
			"origin_local_in": local_origin,
			"angle_local_rad": angle_local,
			"origin_world_in": origin,
			"range_in": snappedf(measured, 0.001),
			"expected_in": exp_out,
			"world_xy": world_hit,
			"is_vehicle": classify_tof_hit(measured, expected, gate_in),
			"dropped": false,
		})

	return results


static func _camera_visible(
	pose_in: Vector3,
	target_in: Vector2,
	forward_in: float,
	fov_rad: float,
	max_range_in: float
) -> Dictionary:
	var ox := pose_in.x + forward_in * cos(pose_in.z)
	var oy := pose_in.y + forward_in * sin(pose_in.z)
	var dx := target_in.x - ox
	var dy := target_in.y - oy
	var r := hypot(dx, dy)
	if not is_finite(r) or r > max_range_in or r < 1e-9:
		return {"visible": false, "range_in": -1.0, "bearing_rad": 0.0, "origin_in": Vector2(ox, oy)}
	var bearing := wrap_angle(atan2(dy, dx) - pose_in.z)
	if absf(bearing) > fov_rad:
		return {"visible": false, "range_in": -1.0, "bearing_rad": 0.0, "origin_in": Vector2(ox, oy)}
	return {"visible": true, "range_in": r, "bearing_rad": bearing, "origin_in": Vector2(ox, oy)}


static func _is_sightline_occluded(
	origin: Vector2,
	target: Vector2,
	barrier_polys: Array[PackedVector2Array],
	plush_polys: Array[PackedVector2Array],
	skip_plush_idx: int = -1
) -> String:
	var delta := target - origin
	var dist := delta.length()
	if not is_finite(dist) or dist <= 1e-6:
		return ""
	var max_d := maxf(0.0, dist - 0.15)
	if max_d <= 1e-6:
		return ""
	var ray_ang := atan2(delta.y, delta.x)
	if not barrier_polys.is_empty():
		var bd := ray_cast_polygons(origin, ray_ang, barrier_polys, max_d)
		if bd >= 0.0 and bd < max_d:
			return "barrier"
	for pi in range(plush_polys.size()):
		if pi == skip_plush_idx:
			continue
		var pd := ray_cast_polygons(origin, ray_ang, [plush_polys[pi]], max_d)
		if pd >= 0.0 and pd < max_d:
			return "plush"
	return ""


static func read_camera(
	pose_in: Vector3,
	tag_pose_in: Vector2,
	tag_id: int,
	flag_pose_in: Vector2,
	flag_up: bool,
	forward_in: float = CAMERA_FORWARD_IN,
	fov_rad: float = CAMERA_FOV_RAD,
	max_range_in: float = CAMERA_MAX_RANGE_IN,
	opts: Dictionary = {}
) -> Dictionary:
	var tag_vis := _camera_visible(pose_in, tag_pose_in, forward_in, fov_rad, max_range_in)
	var flag_vis := _camera_visible(pose_in, flag_pose_in, forward_in, fov_rad, max_range_in)
	var cam_origin: Vector2 = tag_vis["origin_in"]
	var tag_ok := bool(tag_vis["visible"])
	var flag_ok := bool(flag_vis["visible"])
	var tag_range := float(tag_vis["range_in"]) if tag_ok else -1.0
	var tag_bearing := float(tag_vis["bearing_rad"]) if tag_ok else 0.0
	var flag_range := float(flag_vis["range_in"]) if flag_ok else -1.0
	var flag_bearing := float(flag_vis["bearing_rad"]) if flag_ok else 0.0

	# 1. cos(incidence) foreshortening of the 37.8 mm inner tagStandard41h12 quad
	var tag_normal := Vector2(-1.0, 0.0)
	var tn_v: Variant = opts.get("tag_normal_in", null)
	if tn_v is Vector2 and (tn_v as Vector2).length_squared() > 1e-8:
		tag_normal = (tn_v as Vector2).normalized()
	elif opts.has("tag_yaw_rad"):
		var tyaw := float(opts.get("tag_yaw_rad", 0.0))
		tag_normal = Vector2(-cos(tyaw), -sin(tyaw))
	var to_cam := cam_origin - tag_pose_in
	var abs_cos := 1.0
	if to_cam.length_squared() > 1e-9:
		abs_cos = clampf(absf(to_cam.normalized().dot(tag_normal)), 0.0, 1.0)
	var foreshorten_on := bool(opts.get("foreshortening_enabled", true))
	var oblique_t := clampf(abs_cos / TAG_OBLIQUE_COS_MIN, 0.0, 1.0) if foreshorten_on else 1.0
	var eff_max_range := max_range_in * oblique_t
	var tag_range_sigma := (0.20 + 0.80 * (1.0 - oblique_t) / maxf(abs_cos, 0.05)) if foreshorten_on else 0.20
	var tag_apparent_mm := TAG_INNER_QUAD_MM * abs_cos
	var foreshortened_lost := false
	if foreshorten_on and tag_ok and tag_range > eff_max_range:
		tag_ok = false
		tag_range = -1.0
		tag_bearing = 0.0
		foreshortened_lost = true

	# 2. 2D sightline raycast occlusion against walls/barriers and intervening plush obstacles
	var world_v: Variant = opts.get("world", null)
	var world_obj: RulesetWorld = world_v as RulesetWorld if world_v is RulesetWorld else null
	var has_occ_inputs := (world_obj != null) or opts.has("barriers_in") or opts.has("plush_obstacles") or opts.has("obstacles")
	var occlusion_enabled := bool(opts.get("camera_occlusion_enabled", has_occ_inputs))
	var barrier_polys: Array[PackedVector2Array] = []
	var plush_list: Array = []
	var plush_polys: Array[PackedVector2Array] = []
	if occlusion_enabled:
		if opts.has("barrier_polys") and (opts["barrier_polys"] is Array):
			for bp in (opts["barrier_polys"] as Array):
				if bp is PackedVector2Array:
					barrier_polys.append(bp as PackedVector2Array)
		elif opts.has("barriers_in"):
			barrier_polys = barriers_to_polygons(opts["barriers_in"] as Array)
		elif world_obj != null:
			barrier_polys = world_obj.get_physical_barrier_polygons()
		if opts.has("plush_obstacles"):
			plush_list = opts.get("plush_obstacles", [])
		elif opts.has("obstacles"):
			plush_list = opts.get("obstacles", [])
		elif world_obj != null:
			plush_list = world_obj.obstacles
		if opts.has("plush_polys") and (opts["plush_polys"] is Array):
			for pp in (opts["plush_polys"] as Array):
				if pp is PackedVector2Array:
					plush_polys.append(pp as PackedVector2Array)
		else:
			plush_polys = obstacles_to_polygons(plush_list)

	var tag_occluded := false
	var tag_occ_reason := ""
	if occlusion_enabled and tag_ok:
		tag_occ_reason = _is_sightline_occluded(cam_origin, tag_pose_in, barrier_polys, plush_polys)
		if not tag_occ_reason.is_empty():
			tag_occluded = true
			tag_ok = false
			tag_range = -1.0
			tag_bearing = 0.0

	var flag_occluded := false
	var flag_occ_reason := ""
	if occlusion_enabled and flag_ok:
		flag_occ_reason = _is_sightline_occluded(cam_origin, flag_pose_in, barrier_polys, plush_polys)
		if not flag_occ_reason.is_empty():
			flag_occluded = true
			flag_ok = false
			flag_range = -1.0
			flag_bearing = 0.0

	# 3. High-yaw-rate motion-blur dropout gate
	var w_raw := float(opts.get("w_rad_s", 0.0))
	var w_abs := absf(w_raw) if is_finite(w_raw) else 0.0
	var motion_blur_active := w_abs > CAMERA_MOTION_BLUR_W_RAD_S
	var blur_sev := clampf((w_abs - CAMERA_MOTION_BLUR_W_RAD_S) / 2.8, 0.0, 1.0) if motion_blur_active else 0.0
	var blur_drop_prob := clampf(0.15 + 0.70 * blur_sev, 0.0, 0.90) if motion_blur_active else 0.0
	var blur_bearing_sigma := (0.03 + 0.10 * blur_sev) if motion_blur_active else 0.0
	var motion_blur_dropped := false
	var rng_v: Variant = opts.get("rng", null)
	var rng_obj: RandomNumberGenerator = rng_v as RandomNumberGenerator if rng_v is RandomNumberGenerator else null

	if motion_blur_active:
		if rng_obj != null:
			if rng_obj.randf() < blur_drop_prob:
				motion_blur_dropped = true
				tag_ok = false
				tag_range = -1.0
				tag_bearing = 0.0
				flag_ok = false
				flag_range = -1.0
				flag_bearing = 0.0
			else:
				if tag_ok:
					tag_bearing = wrap_angle(tag_bearing + rng_obj.randfn(0.0, blur_bearing_sigma))
					if absf(tag_bearing) > fov_rad:
						tag_ok = false
						tag_range = -1.0
						tag_bearing = 0.0
				if flag_ok:
					flag_bearing = wrap_angle(flag_bearing + rng_obj.randfn(0.0, blur_bearing_sigma))
					if absf(flag_bearing) > fov_rad:
						flag_ok = false
						flag_range = -1.0
						flag_bearing = 0.0

	if tag_ok and rng_obj != null and bool(opts.get("apply_range_noise", false)):
		tag_range = maxf(0.1, tag_range + rng_obj.randfn(0.0, tag_range_sigma))

	# Optional plush target sightline visibility
	var plush_targets: Array[Dictionary] = []
	var include_plush_targets := bool(opts.get("include_plush_targets", true))
	if include_plush_targets and occlusion_enabled and not plush_list.is_empty():
		for pi in range(plush_list.size()):
			var pitem: Variant = plush_list[pi]
			if not (pitem is Dictionary):
				continue
			var pd: Dictionary = pitem as Dictionary
			var pt := Vector2(float(pd.get("cx_in", pd.get("cx", 0.0))), float(pd.get("cy_in", pd.get("cy", 0.0))))
			var pv := _camera_visible(pose_in, pt, forward_in, fov_rad, max_range_in)
			var p_in_fov := bool(pv["visible"])
			var p_occ := ""
			if p_in_fov:
				p_occ = _is_sightline_occluded(cam_origin, pt, barrier_polys, plush_polys, pi)
			var p_vis := p_in_fov and p_occ.is_empty() and not motion_blur_dropped
			plush_targets.append({
				"id": str(pd.get("id", "plush_%d" % pi)),
				"visible": p_vis,
				"occluded": not p_occ.is_empty(),
				"occlusion_reason": p_occ,
				"range_in": float(pv["range_in"]) if p_vis else -1.0,
				"bearing_rad": float(pv["bearing_rad"]) if p_vis else 0.0,
			})

	# Optional zero-oracle onboard-camera blue-tire detector (FOV-, occlusion-, blur-gated noisy bearing/range)
	var blue_tire_visible := false
	var blue_tire_occluded := false
	var blue_tire_occ_reason := ""
	var blue_tire_range := -1.0
	var blue_tire_bearing := 0.0
	if opts.has("blue_tire_pos_in") and (opts["blue_tire_pos_in"] is Vector2):
		var b_pos: Vector2 = opts["blue_tire_pos_in"] as Vector2
		if is_finite(b_pos.x) and is_finite(b_pos.y):
			var blue_max_r := float(opts.get("blue_tire_max_range_in", max_range_in))
			var bv := _camera_visible(pose_in, b_pos, forward_in, fov_rad, blue_max_r)
			blue_tire_visible = bool(bv["visible"])
			blue_tire_range = float(bv["range_in"])
			blue_tire_bearing = float(bv["bearing_rad"])
			if occlusion_enabled and blue_tire_visible:
				blue_tire_occ_reason = _is_sightline_occluded(cam_origin, b_pos, barrier_polys, plush_polys)
				if not blue_tire_occ_reason.is_empty():
					blue_tire_occluded = true
					blue_tire_visible = false
					blue_tire_range = -1.0
					blue_tire_bearing = 0.0
			if blue_tire_visible and motion_blur_dropped:
				blue_tire_visible = false
				blue_tire_range = -1.0
				blue_tire_bearing = 0.0
			if blue_tire_visible and rng_obj != null:
				if motion_blur_active:
					blue_tire_bearing = wrap_angle(blue_tire_bearing + rng_obj.randfn(0.0, blur_bearing_sigma))
					if absf(blue_tire_bearing) > fov_rad:
						blue_tire_visible = false
						blue_tire_range = -1.0
						blue_tire_bearing = 0.0
				if blue_tire_visible and bool(opts.get("apply_blue_tire_noise", opts.get("apply_range_noise", false))):
					var b_rsig := maxf(0.0, float(opts.get("blue_tire_noise_range_in", 0.25)))
					var b_bsig := maxf(0.0, float(opts.get("blue_tire_noise_bearing_rad", 0.015)))
					if b_rsig > 0.0:
						blue_tire_range = maxf(0.25, blue_tire_range + rng_obj.randfn(0.0, b_rsig))
					if b_bsig > 0.0:
						blue_tire_bearing = wrap_angle(blue_tire_bearing + rng_obj.randfn(0.0, b_bsig))

	return {
		"camera_origin_in": cam_origin,
		"tag_visible": tag_ok,
		"tag_id": tag_id if tag_ok else 0,
		"tag_range_in": tag_range if tag_ok else -1.0,
		"tag_bearing_rad": tag_bearing if tag_ok else 0.0,
		"tag_cos_incidence": snappedf(abs_cos, 0.0001),
		"tag_apparent_width_mm": snappedf(tag_apparent_mm, 0.01),
		"tag_range_sigma_in": snappedf(tag_range_sigma, 0.001),
		"tag_effective_max_range_in": snappedf(eff_max_range, 0.01),
		"tag_foreshortened_lost": foreshortened_lost,
		"tag_occluded": tag_occluded,
		"tag_occlusion_reason": tag_occ_reason,
		"flag_visible": flag_ok,
		"flag_known": flag_ok,
		"flag_up": flag_up if flag_ok else false,
		"flag_range_in": flag_range if flag_ok else -1.0,
		"flag_bearing_rad": flag_bearing if flag_ok else 0.0,
		"flag_occluded": flag_occluded,
		"flag_occlusion_reason": flag_occ_reason,
		"blue_tire_visible": blue_tire_visible,
		"blue_tire_occluded": blue_tire_occluded,
		"blue_tire_occlusion_reason": blue_tire_occ_reason,
		"blue_tire_range_in": snappedf(blue_tire_range, 0.001) if blue_tire_visible else -1.0,
		"blue_tire_bearing_rad": snappedf(blue_tire_bearing, 0.0001) if blue_tire_visible else 0.0,
		"motion_blur_active": motion_blur_active,
		"motion_blur_dropped": motion_blur_dropped,
		"motion_blur_drop_prob": snappedf(blur_drop_prob, 0.001),
		"motion_blur_bearing_sigma_rad": snappedf(blur_bearing_sigma, 0.001),
		"plush_targets": plush_targets,
	}


static func is_over_checker_band(pos_in: Vector2, world: RulesetWorld) -> bool:
	var x0 := 25.0
	var x1 := 29.0
	var low_y := Vector2(1.0, 16.0)
	var high_y := Vector2(32.0, 47.0)
	if world != null and not world.checker_band_in.is_empty():
		var cb := world.checker_band_in
		x0 = float(cb.get("x0", 25.0))
		x1 = float(cb.get("x1", 29.0))
		low_y = cb.get("low_y", Vector2(1.0, 16.0))
		high_y = cb.get("high_y", Vector2(32.0, 47.0))
	if pos_in.x < x0 or pos_in.x > x1:
		return false
	return (pos_in.y >= low_y.x and pos_in.y <= low_y.y) or (pos_in.y >= high_y.x and pos_in.y <= high_y.y)


static func detect_lap_line(pose_in: Vector3, prev_pose_in: Vector3, world: RulesetWorld) -> bool:
	var now_over := is_over_checker_band(Vector2(pose_in.x, pose_in.y), world)
	if not now_over:
		return false
	var was_over := is_over_checker_band(Vector2(prev_pose_in.x, prev_pose_in.y), world)
	if was_over:
		return false
	return Vector2(pose_in.x - prev_pose_in.x, pose_in.y - prev_pose_in.y).length() > 1e-9
