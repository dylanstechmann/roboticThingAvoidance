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
	var min_hits: int = 3
	var cluster_in: float = 6.0
	var guide_length_in: float = 8.55
	var guide_width_in: float = 8.2
	var centre_y_in: float = CENTRE_Y_IN
	var estimate_center: bool = false
	var clusters: Array[Dictionary] = []
	var last_pose_in: Vector3 = Vector3.ZERO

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

	func _merge_overlapping_clusters() -> void:
		if not estimate_center or clusters.size() < 2:
			return
		var merge_dist := maxf(3.6, 0.78 * minf(guide_length_in, guide_width_in))
		var overlap_dx := maxf(4.6, 0.90 * guide_length_in)
		var overlap_dy := maxf(3.8, 0.90 * guide_width_in)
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
					pts_i.append_array(cj.get("points", []))
					var ec := _cluster_estimated_center(ci)
					ci["cx"] = ec.x
					ci["cy"] = ec.y
					clusters.remove_at(merged_j)
					changed = true
					break

	func clear() -> void:
		clusters.clear()
		last_pose_in = Vector3.ZERO

	func add(hits: Array, pose_in: Vector3) -> void:
		last_pose_in = pose_in
		for h in hits:
			if not (h is Dictionary):
				continue
			var hit: Dictionary = h
			if bool(hit.get("dropped", false)) or not bool(hit.get("is_vehicle", false)):
				continue
			var world_pt: Variant = hit.get("world_xy", null)
			if not (world_pt is Vector2):
				continue
			var pt: Vector2 = world_pt
			if not is_finite(pt.x) or not is_finite(pt.y):
				continue

			var ray_dir := Vector2.ZERO
			var orig_v: Variant = hit.get("origin_world_in", null)
			if orig_v is Vector2:
				var rv: Vector2 = pt - (orig_v as Vector2)
				if rv.length_squared() > 1e-6:
					ray_dir = rv.normalized()
			elif is_finite(pose_in.x) and is_finite(pose_in.y):
				var rv2 := pt - Vector2(pose_in.x, pose_in.y)
				if rv2.length_squared() > 1e-6:
					ray_dir = rv2.normalized()

			var best_idx := -1
			var best_dist := INF
			for idx in range(clusters.size()):
				var c: Dictionary = clusters[idx]
				var ref_center := _cluster_estimated_center(c) if estimate_center else Vector2(float(c["cx"]), float(c["cy"]))
				var d := hypot_v(pt - ref_center)
				if d < best_dist:
					best_dist = d
					best_idx = idx

			if best_idx >= 0 and best_dist <= cluster_in:
				var c: Dictionary = clusters[best_idx]
				var count := int(c["count"]) + 1
				var sx := float(c["sx"]) + pt.x
				var sy := float(c["sy"]) + pt.y
				c["count"] = count
				c["clear_hits"] = 0
				c["sx"] = sx
				c["sy"] = sy
				c["dir_sx"] = float(c.get("dir_sx", 0.0)) + ray_dir.x
				c["dir_sy"] = float(c.get("dir_sy", 0.0)) + ray_dir.y
				c["min_x"] = minf(float(c.get("min_x", pt.x)), pt.x)
				c["max_x"] = maxf(float(c.get("max_x", pt.x)), pt.x)
				c["min_y"] = minf(float(c.get("min_y", pt.y)), pt.y)
				c["max_y"] = maxf(float(c.get("max_y", pt.y)), pt.y)
				if estimate_center:
					var ec := _cluster_estimated_center(c)
					c["cx"] = ec.x
					c["cy"] = ec.y
				else:
					c["cx"] = sx / float(count)
					c["cy"] = sy / float(count)
				var pts: Array = c["points"]
				pts.append(pt)
			else:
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
					"points": [pt],
				}
				if estimate_center:
					var ec0 := _cluster_estimated_center(nc)
					nc["cx"] = ec0.x
					nc["cy"] = ec0.y
				clusters.append(nc)
		if estimate_center and clusters.size() >= 2:
			_merge_overlapping_clusters()

	func prune_ray_cleared(hits: Array, clear_threshold: int = 6) -> int:
		if clusters.is_empty() or hits.is_empty():
			return 0
		var removed := 0
		for h in hits:
			if not (h is Dictionary):
				continue
			var hit: Dictionary = h
			if bool(hit.get("dropped", false)):
				continue
			var r_in := float(hit.get("range_in", -1.0))
			if r_in <= 5.5:
				continue
			var orig_v: Variant = hit.get("origin_world_in", null)
			var end_v: Variant = hit.get("world_xy", null)
			if not (orig_v is Vector2) or not (end_v is Vector2):
				continue
			var orig: Vector2 = orig_v
			var ray_vec: Vector2 = (end_v as Vector2) - orig
			var ray_len := ray_vec.length()
			if ray_len <= 5.5:
				continue
			var dir := ray_vec / ray_len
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
		return removed

	func vehicles() -> Array[Dictionary]:
		var out: Array[Dictionary] = []
		for idx in range(clusters.size()):
			var c: Dictionary = clusters[idx]
			var cnt := int(c.get("count", 0))
			if cnt < min_hits:
				continue
			var cx := snappedf(float(c["cx"]), 0.01)
			var cy := snappedf(float(c["cy"]), 0.01)
			var pts: Array = c.get("points", [])
			out.append({
				"id": "vmap_%d" % idx,
				"cx_in": cx,
				"cy_in": cy,
				"cx": cx,
				"cy": cy,
				"yaw_rad": 0.0,
				"yaw": 0.0,
				"side": "low" if cy < centre_y_in else "high",
				"hits": cnt,
				"seen_extent_in": snappedf(_extent_in(pts), 0.01),
				"assumed_depth_in": guide_length_in,
				"length_in": guide_length_in,
				"width_in": guide_width_in,
			})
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
	return axis_rect_polygon(
		float(barrier.get("x0", 0.0)),
		float(barrier.get("y0", 0.0)),
		float(barrier.get("x1", 0.0)),
		float(barrier.get("y1", 0.0))
	)


static func obstacle_to_polygon(obs: Variant) -> PackedVector2Array:
	if obs is PackedVector2Array:
		return obs
	if obs is Array:
		var pts := PackedVector2Array()
		for item in obs:
			if item is Vector2:
				pts.append(item)
			elif item is Array and item.size() >= 2:
				pts.append(Vector2(float(item[0]), float(item[1])))
		return pts
	if obs is Dictionary:
		var d: Dictionary = obs
		var cx := float(d.get("cx_in", d.get("cx", 0.0)))
		var cy := float(d.get("cy_in", d.get("cy", 0.0)))
		if d.has("x0") and d.has("y0") and d.has("x1") and d.has("y1"):
			return axis_rect_polygon(float(d["x0"]), float(d["y0"]), float(d["x1"]), float(d["y1"]))
		if str(d.get("kind", "")) == "human_disc" or (d.has("radius_in") and float(d.get("radius_in", 0.0)) > 0.0):
			var r := float(d.get("radius_in", 5.0))
			return regular_polygon(cx, cy, r, 24)
		var yaw := float(d.get("yaw_rad", d.get("yaw", 0.0)))
		var len_in := float(d.get("length_in", 8.55))
		var wid_in := float(d.get("width_in", 8.2))
		return RulesetWorld.obstacle_footprint(len_in, wid_in, cx, cy, yaw)
	return PackedVector2Array()


static func barriers_to_polygons(barriers_in: Array) -> Array[PackedVector2Array]:
	var polys: Array[PackedVector2Array] = []
	for b in barriers_in:
		if b is Dictionary:
			polys.append(barrier_to_polygon(b))
		elif b is PackedVector2Array:
			polys.append(b)
	return polys


static func obstacles_to_polygons(obstacles: Array) -> Array[PackedVector2Array]:
	var polys: Array[PackedVector2Array] = []
	for obs in obstacles:
		var poly := obstacle_to_polygon(obs)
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
	inner_ring: PackedVector2Array
) -> Array[bool]:
	var out: Array[bool] = []
	for offset in REFLECTANCE_OFFSETS:
		out.append(band_white(to_world(pose_in, offset), outer_ring, inner_ring))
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
	if a.size() < 3 or b.size() < 3:
		return INF
	var axes: Array[Vector2] = []
	var polys: Array[PackedVector2Array] = [a, b]
	for poly in polys:
		var n := poly.size()
		for i in range(n):
			var p0 := poly[i]
			var p1 := poly[(i + 1) % n]
			var edge := p1 - p0
			var len_e := edge.length()
			if len_e > 1e-12:
				axes.append(Vector2(-edge.y / len_e, edge.x / len_e))
	var best := -INF
	for axis in axes:
		var a0 := INF
		var a1 := -INF
		for p in a:
			var proj := p.dot(axis)
			a0 = minf(a0, proj)
			a1 = maxf(a1, proj)
		var b0 := INF
		var b1 := -INF
		for p in b:
			var proj := p.dot(axis)
			b0 = minf(b0, proj)
			b1 = maxf(b1, proj)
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


static func get_tof_rays(suite_id: String) -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	if suite_id == "reflectance_and_cam_only":
		return out
	var source: Array = VEHICLE_RAYS_9 if suite_id == "tof_9ray_wide_plus_cam" else VEHICLE_RAYS_5
	for item in source:
		out.append((item as Dictionary).duplicate())
	return out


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
	gate_in: float = VEHICLE_GATE_IN
) -> Array[Dictionary]:
	var rays := get_tof_rays(suite_id)
	var results: Array[Dictionary] = []
	if rays.is_empty():
		return results

	var barrier_polys := barriers_to_polygons(world.barriers_in if world != null else [])
	var obs_polys := obstacles_to_polygons(obstacles)
	var all_polys: Array[PackedVector2Array] = []
	all_polys.append_array(barrier_polys)
	all_polys.append_array(obs_polys)

	var eff_noise := noise_in if noise_in >= 0.0 else (TOF_NOISE_IN if rng != null else 0.0)
	var eff_dropout := dropout if dropout >= 0.0 else (TOF_DROPOUT if rng != null else 0.0)

	for r in rays:
		var idx := int(r["index"])
		var local_origin := Vector2(float(r["forward_in"]), float(r["lateral_in"]))
		var angle_local := float(r["angle_rad"])
		var origin := to_world(pose_in, local_origin)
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

		var d := ray_cast_polygons(origin, angle_world, all_polys, max_range_in)
		var expected := ray_cast_polygons(origin, angle_world, barrier_polys, max_range_in)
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


static func read_camera(
	pose_in: Vector3,
	tag_pose_in: Vector2,
	tag_id: int,
	flag_pose_in: Vector2,
	flag_up: bool,
	forward_in: float = CAMERA_FORWARD_IN,
	fov_rad: float = CAMERA_FOV_RAD,
	max_range_in: float = CAMERA_MAX_RANGE_IN
) -> Dictionary:
	var tag_vis := _camera_visible(pose_in, tag_pose_in, forward_in, fov_rad, max_range_in)
	var flag_vis := _camera_visible(pose_in, flag_pose_in, forward_in, fov_rad, max_range_in)
	var tag_ok := bool(tag_vis["visible"])
	var flag_ok := bool(flag_vis["visible"])
	return {
		"camera_origin_in": tag_vis["origin_in"],
		"tag_visible": tag_ok,
		"tag_id": tag_id if tag_ok else 0,
		"tag_range_in": float(tag_vis["range_in"]) if tag_ok else -1.0,
		"tag_bearing_rad": float(tag_vis["bearing_rad"]) if tag_ok else 0.0,
		"flag_visible": flag_ok,
		"flag_known": flag_ok,
		"flag_up": flag_up if flag_ok else false,
		"flag_range_in": float(flag_vis["range_in"]) if flag_ok else -1.0,
		"flag_bearing_rad": float(flag_vis["bearing_rad"]) if flag_ok else 0.0,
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
