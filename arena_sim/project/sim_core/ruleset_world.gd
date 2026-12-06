class_name RulesetWorld
extends RefCounted

const QUADRANT_ORDER: Array[String] = ["low_west", "low_east", "high_west", "high_east"]
const VALID_OBSTACLE_PRESETS: Array[String] = ["single_plush", "guide_4pack", "world_default"]
const SINGLE_PLUSH_SHAPE := {
	"id": "single_plush",
	"length_in": 5.0,
	"width_in": 4.2,
	"height_in": 4.0,
	"source": "Estimated single Melissa & Doug #9168 plush car from GM2 Appendix E photo / ASIN B00EX5K1GG 4-pack (not caliper-measured)",
}
const GUIDE_4PACK_SHAPE := {
	"id": "guide_plush",
	"length_in": 8.55,
	"width_in": 8.2,
	"height_in": 4.5,
	"source": "Arena Build Guide p. 11 literal (8.55 x 8.2 x 4.5 in; matches 4-pack set dimensions)",
}

var world_id: String = ""
var description: String = ""
var experimental_placeholder: bool = false
var placeholder_reason: String = ""
var direction: String = "ccw"
var lap_mode: String = "line"
var lap: String = "line"
var drive_mode: String = "drive"
var body_id: String = "square10"
var body_shape: String = "square"
var footprint_in: float = 10.0
var lane_rule: String = "advisory"
var reading: String = "offsets"
var yaw_mode: String = "aligned"

var divider_variant: String = "cad_1x1"
var divider_width_in: float = 1.0
var divider_height_in: float = 1.0
var wall_thickness_in: float = 1.0
var wall_height_in: float = 4.0
var obstacle_preset: String = "world_default"

var seed: int = 100
var seed_split: String = "eval"

var board_rect_in: Rect2 = Rect2(0.0, 0.0, 96.0, 48.0)
var walls_inner_in: Rect2 = Rect2(1.0, 1.0, 94.0, 46.0)
var center_divider_in: Dictionary = {}
var pit_divider_in: Dictionary = {}
var barriers_in: Array[Dictionary] = []
var pit_boxes_in: Array[Dictionary] = []
var pit_openings_in: Array[Dictionary] = []
var start_box_in: Dictionary = {}
var checker_band_in: Dictionary = {}

var tag_pose_in: Vector2 = Vector2(28.0, 39.0)
var flag_pose_in: Vector2 = Vector2(30.0, 39.0)
var pit_fraction: float = 0.75

var shape: Dictionary = {}
var empty_quadrant: String = ""
var obstacles: Array[Dictionary] = []
var assigned_box: int = 1
var catalog_sha256: String = ""

var _quadrant_x_ranges: Array = [[44.0, 60.0], [64.0, 80.0]]
var _wall_x0: float = 1.0
var _wall_y0: float = 1.0
var _wall_x1: float = 95.0
var _wall_y1: float = 47.0
var _cd_y0: float = 23.5
var _cd_y1: float = 24.5


static func list_divider_variants(catalog: ArenaCatalog) -> Array[String]:
	var out: Array[String] = []
	if catalog == null or not catalog.is_valid():
		return out
	var field := catalog.get_field()
	var features: Dictionary = field.get("features", {})
	var cd: Dictionary = features.get("center_divider", {})
	var variants: Array = cd.get("variants", [])
	for v in variants:
		if v is Dictionary and v.has("id"):
			out.append(str(v["id"]))
	return out


static func list_obstacle_presets() -> Array[String]:
	return VALID_OBSTACLE_PRESETS.duplicate()


static func build(
	catalog: ArenaCatalog,
	p_world_id: String,
	p_divider_variant: String = "cad_1x1",
	p_wall_thickness_in: float = 1.0,
	p_seed: int = 100,
	p_obstacle_preset: String = "world_default"
) -> RulesetWorld:
	if catalog == null or not catalog.is_valid():
		return null
	if not catalog.has_world(p_world_id):
		return null
	if not is_finite(p_wall_thickness_in) or p_wall_thickness_in <= 0.0 or p_wall_thickness_in > 4.0:
		return null
	var clean_preset := p_obstacle_preset.strip_edges().to_lower()
	if clean_preset.is_empty():
		clean_preset = "world_default"
	if not (clean_preset in VALID_OBSTACLE_PRESETS):
		return null

	var field := catalog.get_field()
	var features: Dictionary = field.get("features", {})
	var cd_cfg: Dictionary = features.get("center_divider", {})
	var variants: Array = cd_cfg.get("variants", [])
	var chosen_variant: Dictionary = {}
	for v in variants:
		if v is Dictionary and str(v.get("id", "")) == p_divider_variant:
			chosen_variant = v
			break
	if chosen_variant.is_empty():
		return null

	var spec := catalog.get_world(p_world_id)
	var world := RulesetWorld.new()
	world.catalog_sha256 = catalog.get_catalog_sha256()
	world.world_id = p_world_id
	world.description = str(spec.get("description", ""))
	world.experimental_placeholder = bool(spec.get("experimental_placeholder", false))
	world.placeholder_reason = str(spec.get("placeholder_reason", ""))
	world.direction = str(spec.get("direction", "ccw"))
	world.lap = str(spec.get("lap", "line"))
	world.lap_mode = world.lap
	world.drive_mode = str(spec.get("lap_mode", "drive"))
	world.body_id = str(spec.get("body", "square10"))
	world.body_shape = str(spec.get("footprint_kind", "square"))
	world.footprint_in = float(spec.get("footprint_in", 10.0))
	world.lane_rule = str(spec.get("lane_rule", "advisory"))
	world.reading = str(spec.get("reading", "offsets"))
	world.yaw_mode = str(spec.get("yaw_mode", "aligned"))

	var tag_arr: Array = spec.get("tag_pose", [28.0, 39.0])
	if tag_arr.size() >= 2:
		world.tag_pose_in = Vector2(float(tag_arr[0]), float(tag_arr[1]))
	var flag_arr: Array = spec.get("flag_pose", [30.0, 39.0])
	if flag_arr.size() >= 2:
		world.flag_pose_in = Vector2(float(flag_arr[0]), float(flag_arr[1]))
	world.pit_fraction = float(spec.get("pit_fraction", 0.75))

	world.divider_variant = p_divider_variant
	world.divider_width_in = float(chosen_variant.get("width_in", 1.0))
	world.divider_height_in = float(chosen_variant.get("height_in", 1.0))
	world.wall_thickness_in = p_wall_thickness_in
	world.seed = p_seed
	if p_seed >= 0 and p_seed < 100:
		world.seed_split = "train"
	elif p_seed >= 100 and p_seed <= 119:
		world.seed_split = "eval"
	else:
		world.seed_split = "custom"

	# Board & outer walls
	var board_cfg: Dictionary = features.get("board", {})
	var brect: Array = board_cfg.get("rect", [0.0, 0.0, 96.0, 48.0])
	var bx0 := float(brect[0])
	var by0 := float(brect[1])
	var bx1 := float(brect[2])
	var by1 := float(brect[3])
	world.board_rect_in = Rect2(bx0, by0, bx1 - bx0, by1 - by0)

	var walls_cfg: Dictionary = features.get("walls", {})
	world.wall_height_in = float(walls_cfg.get("height_in", 4.0))
	world._wall_x0 = bx0 + p_wall_thickness_in
	world._wall_y0 = by0 + p_wall_thickness_in
	world._wall_x1 = bx1 - p_wall_thickness_in
	world._wall_y1 = by1 - p_wall_thickness_in
	world.walls_inner_in = Rect2(
		world._wall_x0,
		world._wall_y0,
		world._wall_x1 - world._wall_x0,
		world._wall_y1 - world._wall_y0
	)

	# Center divider
	var cd_rect: Array = cd_cfg.get("rect", [44.0, 23.5, 80.0, 24.5])
	var cd_x0 := float(cd_rect[0])
	var cd_x1 := float(cd_rect[2])
	var cd_center_y := 0.5 * (float(cd_rect[1]) + float(cd_rect[3]))
	var cd_half := 0.5 * world.divider_width_in
	world._cd_y0 = cd_center_y - cd_half
	world._cd_y1 = cd_center_y + cd_half
	world.center_divider_in = {
		"x0": cd_x0,
		"y0": world._cd_y0,
		"x1": cd_x1,
		"y1": world._cd_y1,
		"width_in": world.divider_width_in,
		"height_in": world.divider_height_in,
		"rect_in": Rect2(cd_x0, world._cd_y0, cd_x1 - cd_x0, world._cd_y1 - world._cd_y0),
	}

	# Pit divider
	var pd_cfg: Dictionary = features.get("pit_divider", {})
	var pd_rect: Array = pd_cfg.get("rect", [26.479, 16.026, 27.999, 31.979])
	var pd_h := float(pd_cfg.get("height_in", 1.0))
	world.pit_divider_in = _make_rect_dict(
		float(pd_rect[0]),
		float(pd_rect[1]),
		float(pd_rect[2]),
		float(pd_rect[3]),
		pd_h
	)

	# 6 physical barrier rectangles (4 walls + center divider + pit divider)
	var t := p_wall_thickness_in
	var wh := world.wall_height_in
	world.barriers_in = [
		_make_barrier("wall_low_y", "wall", world._wall_x0 - t, world._wall_y0 - t, world._wall_x1 + t, world._wall_y0, wh),
		_make_barrier("wall_high_y", "wall", world._wall_x0 - t, world._wall_y1, world._wall_x1 + t, world._wall_y1 + t, wh),
		_make_barrier("wall_pit_end", "wall", world._wall_x0 - t, world._wall_y0, world._wall_x0, world._wall_y1, wh),
		_make_barrier("wall_race_end", "wall", world._wall_x1, world._wall_y0, world._wall_x1 + t, world._wall_y1, wh),
		_make_barrier("center_divider", "divider", cd_x0, world._cd_y0, cd_x1, world._cd_y1, world.divider_height_in),
		_make_barrier("pit_divider", "divider", float(pd_rect[0]), float(pd_rect[1]), float(pd_rect[2]), float(pd_rect[3]), pd_h),
	]

	# Pit boxes 1..3
	var raw_boxes: Array = features.get("pit_boxes", [])
	var boxes: Array[Dictionary] = []
	for b in raw_boxes:
		if b is Dictionary:
			var r: Array = b.get("rect", [0.0, 0.0, 0.0, 0.0])
			var box_dict := _make_rect_dict(float(r[0]), float(r[1]), float(r[2]), float(r[3]), 0.0)
			box_dict["box"] = int(b.get("box", 0))
			boxes.append(box_dict)
	boxes.sort_custom(func(a: Dictionary, b: Dictionary) -> bool: return int(a["box"]) < int(b["box"]))
	world.pit_boxes_in = boxes

	# Pit openings
	var raw_openings: Array = features.get("pit_openings", [])
	var openings: Array[Dictionary] = []
	for op in raw_openings:
		if op is Dictionary:
			var yr: Array = op.get("y", [0.0, 0.0])
			openings.append({
				"id": str(op.get("id", "")),
				"y0": float(yr[0]),
				"y1": float(yr[1]),
				"width_in": float(op.get("width_in", 0.0)),
			})
	world.pit_openings_in = openings

	# Start box
	var sb_cfg: Dictionary = features.get("start_box", {})
	var sb_rect: Array = sb_cfg.get("rect", [13.479, 33.0, 25.479, 45.0])
	world.start_box_in = _make_rect_dict(float(sb_rect[0]), float(sb_rect[1]), float(sb_rect[2]), float(sb_rect[3]), 0.0)

	# Checker band
	var cb_cfg: Dictionary = features.get("checker_band", {})
	var cb_x: Array = cb_cfg.get("x", [25.0, 29.0])
	var cb_low: Array = cb_cfg.get("low_y", [1.0, 16.0])
	var cb_high: Array = cb_cfg.get("high_y", [32.0, 47.0])
	var cb_sq: Array = cb_cfg.get("square_in", [1.333, 1.5])
	world.checker_band_in = {
		"x0": float(cb_x[0]),
		"x1": float(cb_x[1]),
		"low_y": Vector2(float(cb_low[0]), float(cb_low[1])),
		"high_y": Vector2(float(cb_high[0]), float(cb_high[1])),
		"square_in": Vector2(float(cb_sq[0]), float(cb_sq[1])),
		"squares": int(cb_cfg.get("squares", 30)),
	}

	# Quadrant x ranges
	var quad_cfg: Dictionary = features.get("obstacle_quadrants", {})
	var x_ranges: Array = quad_cfg.get("x_ranges", [[44.0, 60.0], [64.0, 80.0]])
	world._quadrant_x_ranges = x_ranges

	# Obstacle shape & deterministic placement
	world.obstacle_preset = clean_preset
	var spec_shape: Dictionary = spec.get("shape", {})
	if clean_preset == "single_plush":
		world.shape = SINGLE_PLUSH_SHAPE.duplicate(true)
	elif clean_preset == "guide_4pack":
		world.shape = GUIDE_4PACK_SHAPE.duplicate(true)
	else:
		world.shape = spec_shape.duplicate(true)
	world._generate_deterministic_layout()

	return world


func corridor_y(side: String) -> Vector2:
	if side == "low":
		return Vector2(_wall_y0, _cd_y0)
	if side == "high":
		return Vector2(_cd_y1, _wall_y1)
	return Vector2.ZERO


func quadrants_in(reading_mode: String = "offsets") -> Dictionary:
	var west: Array = _quadrant_x_ranges[0]
	var east: Array = _quadrant_x_ranges[1]
	var lo := corridor_y("low")
	var hi := corridor_y("high")
	var low_y := Vector2.ZERO
	var high_y := Vector2.ZERO
	if reading_mode == "offsets":
		low_y = Vector2(lo.x + 2.0, lo.y - 2.0)
		high_y = Vector2(hi.x + 2.0, hi.y - 2.0)
	elif reading_mode == "sixteen_from_wall":
		low_y = Vector2(lo.x + 2.0, lo.x + 18.0)
		high_y = Vector2(hi.y - 18.0, hi.y - 2.0)
	elif reading_mode == "sixteen_from_divider":
		low_y = Vector2(lo.y - 18.0, lo.y - 2.0)
		high_y = Vector2(hi.x + 2.0, hi.x + 18.0)
	else:
		low_y = Vector2(lo.x + 2.0, lo.y - 2.0)
		high_y = Vector2(hi.x + 2.0, hi.y - 2.0)

	return {
		"low_west": [float(west[0]), low_y.x, float(west[1]), low_y.y],
		"low_east": [float(east[0]), low_y.x, float(east[1]), low_y.y],
		"high_west": [float(west[0]), high_y.x, float(west[1]), high_y.y],
		"high_east": [float(east[0]), high_y.x, float(east[1]), high_y.y],
	}


func get_pit_box(box_num: int) -> Dictionary:
	for b in pit_boxes_in:
		if int(b.get("box", 0)) == box_num:
			return b
	return {}


static func obstacle_footprint(length_in: float, width_in: float, cx_in: float, cy_in: float, yaw_rad: float) -> PackedVector2Array:
	var c := cos(yaw_rad)
	var s := sin(yaw_rad)
	var hl := 0.5 * length_in
	var hw := 0.5 * width_in
	var local_corners := [
		Vector2(hl, hw),
		Vector2(-hl, hw),
		Vector2(-hl, -hw),
		Vector2(hl, -hw),
	]
	var pts := PackedVector2Array()
	for p in local_corners:
		pts.append(Vector2(cx_in + c * p.x - s * p.y, cy_in + s * p.x + c * p.y))
	return pts


func _generate_deterministic_layout() -> void:
	var rng := RandomNumberGenerator.new()
	rng.seed = seed

	var quads := quadrants_in(reading)
	var empty_idx := rng.randi_range(0, QUADRANT_ORDER.size() - 1)
	empty_quadrant = QUADRANT_ORDER[empty_idx]

	var shape_id := str(shape.get("id", "guide_plush"))
	var len_in := float(shape.get("length_in", 8.55))
	var wid_in := float(shape.get("width_in", 8.2))
	var default_h := 4.0 if (shape_id == "single_plush" or shape_id == "small_toy") else 5.5
	var hgt_in := float(shape.get("height_in", default_h))
	var is_small_placeholder := (shape_id == "small_toy")

	var placed: Array[Dictionary] = []
	for qname in QUADRANT_ORDER:
		if qname == empty_quadrant:
			continue
		var qrect: Array = quads[qname]
		var side := "low" if qname.begins_with("low") else "high"
		var lane := "outer" if rng.randi_range(0, 1) == 0 else "inner"

		var chosen_yaw := 0.0
		var allowed: Dictionary = {}
		for _attempt in range(20):
			if yaw_mode == "aligned":
				if shape_id == "single_plush":
					# Face along the straightaway lane (matches GM2 Appendix E & Build Guide p. 11 field photos)
					chosen_yaw = 0.0 if rng.randi_range(0, 1) == 0 else PI
				else:
					chosen_yaw = 0.0 if rng.randi_range(0, 1) == 0 else PI * 0.5
			else:
				chosen_yaw = rng.randf_range(0.0, PI)
			allowed = _center_range(qrect, side, lane, len_in, wid_in, chosen_yaw)
			if not allowed.is_empty():
				break

		if allowed.is_empty():
			chosen_yaw = 0.0
			allowed = _center_range(qrect, side, lane, len_in, wid_in, chosen_yaw)

		var cx := 0.5 * (float(qrect[0]) + float(qrect[2]))
		var cy := 0.5 * (float(qrect[1]) + float(qrect[3]))
		if not allowed.is_empty():
			cx = rng.randf_range(float(allowed["cx0"]), float(allowed["cx1"]))
			cy = rng.randf_range(float(allowed["cy0"]), float(allowed["cy1"]))

		placed.append({
			"id": "obs_%s" % qname,
			"quadrant": qname,
			"side": side,
			"lane": lane,
			"cx_in": cx,
			"cy_in": cy,
			"yaw_rad": chosen_yaw,
			"shape_id": shape_id,
			"length_in": len_in,
			"width_in": wid_in,
			"height_in": hgt_in,
			"experimental_placeholder": is_small_placeholder,
		})

	obstacles = placed
	assigned_box = rng.randi_range(1, 3)


static func _lane_band(qrect: Array, side: String, lane: String) -> Vector2:
	var y0 := float(qrect[1])
	var y1 := float(qrect[3])
	var mid := 0.5 * (y0 + y1)
	var near_wall_is_low := (side == "low")
	if lane == "outer":
		return Vector2(y0, mid) if near_wall_is_low else Vector2(mid, y1)
	return Vector2(mid, y1) if near_wall_is_low else Vector2(y0, mid)


static func _center_range(qrect: Array, side: String, lane: String, length_in: float, width_in: float, yaw_rad: float) -> Dictionary:
	var x0 := float(qrect[0])
	var y0 := float(qrect[1])
	var x1 := float(qrect[2])
	var y1 := float(qrect[3])
	var c := absf(cos(yaw_rad))
	var s := absf(sin(yaw_rad))
	var hl := 0.5 * length_in
	var hw := 0.5 * width_in
	var hx := c * hl + s * hw
	var hy := s * hl + c * hw
	var band := _lane_band(qrect, side, lane)
	var cx0 := x0 + hx
	var cx1 := x1 - hx
	var cy0 := maxf(band.x, y0 + hy)
	var cy1 := minf(band.y, y1 - hy)
	if cx0 > cx1 + 1e-9 or cy0 > cy1 + 1e-9:
		return {}
	return {
		"cx0": minf(cx0, cx1),
		"cx1": maxf(cx0, cx1),
		"cy0": minf(cy0, cy1),
		"cy1": maxf(cy0, cy1),
	}


static func _make_barrier(id: String, kind: String, x0: float, y0: float, x1: float, y1: float, height_in: float) -> Dictionary:
	var d := _make_rect_dict(x0, y0, x1, y1, height_in)
	d["id"] = id
	d["kind"] = kind
	return d


static func _make_rect_dict(x0: float, y0: float, x1: float, y1: float, height_in: float) -> Dictionary:
	return {
		"x0": x0,
		"y0": y0,
		"x1": x1,
		"y1": y1,
		"center_in": Vector2(0.5 * (x0 + x1), 0.5 * (y0 + y1)),
		"height_in": height_in,
		"rect_in": Rect2(x0, y0, x1 - x0, y1 - y0),
	}
