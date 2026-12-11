class_name RulesetWorld
extends RefCounted

const QUADRANT_ORDER: Array[String] = ["low_west", "low_east", "high_west", "high_east"]
const VALID_OBSTACLE_PRESETS: Array[String] = ["single_plush", "guide_4pack", "world_default"]
const VALID_QUADRANT_READING_MODES: Array[String] = ["offsets", "sixteen_from_wall", "sixteen_from_divider"]
const VALID_APRILTAG_MOUNT_VARIANTS: Array[String] = ["pit_post", "east_divider", "west_wall"]
const VALID_G02_TOLERANCES_IN: Array[float] = [0.0, 0.5, 1.0]
const TIRE_MASS_MIN_G := 60.0
const TIRE_MASS_MAX_G := 160.0
const TIRE_MASS_DEFAULT_G := 78.0
const TIRE_GROUND_MU_MIN := 0.35
const TIRE_GROUND_MU_MAX := 0.90
const TIRE_GROUND_MU_DEFAULT := 0.65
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
var quadrant_reading_mode: String = "offsets"
var apriltag_mount_variant: String = "pit_post"
var yaw_mode: String = "aligned"

var pit_fixture_enabled: bool = true
var tire_mass_g: float = TIRE_MASS_DEFAULT_G
var tire_ground_mu: float = TIRE_GROUND_MU_DEFAULT
var g02_tolerance_in: float = 0.0
var physical_perturbations: Dictionary = {}
var _nominal_tag_pose_in: Vector2 = Vector2(28.0, 39.0)
static var _next_barriers_version: int = 1
var barriers_version: int = 0
var _cached_nominal_barrier_polys: Array[PackedVector2Array] = []
var _cached_physical_barrier_polys: Array[PackedVector2Array] = []
var _cached_physical_barriers_ro: Array[Dictionary] = []
var _cached_nominal_aabb_slab: PackedFloat64Array = PackedFloat64Array()
var _cached_nominal_seg_slab: PackedFloat64Array = PackedFloat64Array()
var _cached_physical_aabb_slab: PackedFloat64Array = PackedFloat64Array()
var _cached_physical_seg_slab: PackedFloat64Array = PackedFloat64Array()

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


static func list_quadrant_reading_modes() -> Array[String]:
	return VALID_QUADRANT_READING_MODES.duplicate()


static func list_apriltag_mount_variants() -> Array[String]:
	return VALID_APRILTAG_MOUNT_VARIANTS.duplicate()


static func list_g02_tolerances_in() -> Array[float]:
	return VALID_G02_TOLERANCES_IN.duplicate()


static func build(
	catalog: ArenaCatalog,
	p_world_id: String,
	p_divider_variant: String = "cad_1x1",
	p_wall_thickness_in: float = 1.0,
	p_seed: int = 100,
	p_obstacle_preset: String = "world_default",
	p_options: Dictionary = {}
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
	world.quadrant_reading_mode = world.reading
	world.yaw_mode = str(spec.get("yaw_mode", "aligned"))

	var tag_arr: Array = spec.get("tag_pose", [28.0, 39.0])
	if tag_arr.size() >= 2:
		world._nominal_tag_pose_in = Vector2(float(tag_arr[0]), float(tag_arr[1]))
		world.tag_pose_in = world._nominal_tag_pose_in
	var flag_arr: Array = spec.get("flag_pose", [30.0, 39.0])
	if flag_arr.size() >= 2:
		world.flag_pose_in = Vector2(float(flag_arr[0]), float(flag_arr[1]))
	world.pit_fraction = float(spec.get("pit_fraction", 0.75))

	if p_options.has("pit_fixture_enabled"):
		world.pit_fixture_enabled = bool(p_options["pit_fixture_enabled"])
	if p_options.has("tire_mass_g") and is_finite(float(p_options["tire_mass_g"])):
		world.tire_mass_g = clampf(float(p_options["tire_mass_g"]), TIRE_MASS_MIN_G, TIRE_MASS_MAX_G)
	if p_options.has("tire_ground_mu") and is_finite(float(p_options["tire_ground_mu"])):
		world.tire_ground_mu = clampf(float(p_options["tire_ground_mu"]), TIRE_GROUND_MU_MIN, TIRE_GROUND_MU_MAX)
	if p_options.has("g02_tolerance_in") and is_finite(float(p_options["g02_tolerance_in"])):
		world.g02_tolerance_in = clampf(float(p_options["g02_tolerance_in"]), 0.0, 1.0)
	if p_options.has("quadrant_reading_mode"):
		var qm := str(p_options["quadrant_reading_mode"]).strip_edges().to_lower()
		if qm in VALID_QUADRANT_READING_MODES:
			world.quadrant_reading_mode = qm
			world.reading = qm
	if p_options.has("apriltag_mount_variant"):
		var tv := str(p_options["apriltag_mount_variant"]).strip_edges().to_lower()
		if tv in VALID_APRILTAG_MOUNT_VARIANTS:
			world.apriltag_mount_variant = tv
			world._apply_apriltag_mount_variant_pose()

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
	world._recompute_physical_perturbations()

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


func set_pit_fixture_enabled(enabled: bool) -> void:
	pit_fixture_enabled = enabled


func set_tire_mass_g(mass_g: float) -> void:
	if is_finite(mass_g):
		tire_mass_g = clampf(mass_g, TIRE_MASS_MIN_G, TIRE_MASS_MAX_G)


func set_tire_ground_mu(mu: float) -> void:
	if is_finite(mu):
		tire_ground_mu = clampf(mu, TIRE_GROUND_MU_MIN, TIRE_GROUND_MU_MAX)


func set_g02_tolerance_in(tol_in: float) -> void:
	if not is_finite(tol_in):
		return
	g02_tolerance_in = clampf(tol_in, 0.0, 1.0)
	_recompute_physical_perturbations()


func set_quadrant_reading_mode(mode: String) -> bool:
	var clean := mode.strip_edges().to_lower()
	if not (clean in VALID_QUADRANT_READING_MODES):
		return false
	quadrant_reading_mode = clean
	reading = clean
	_generate_deterministic_layout()
	_recompute_physical_perturbations()
	return true


func set_apriltag_mount_variant(variant: String) -> bool:
	var clean := variant.strip_edges().to_lower()
	if not (clean in VALID_APRILTAG_MOUNT_VARIANTS):
		return false
	apriltag_mount_variant = clean
	_apply_apriltag_mount_variant_pose()
	_recompute_physical_perturbations()
	return true


func _apply_apriltag_mount_variant_pose() -> void:
	if apriltag_mount_variant == "east_divider":
		tag_pose_in = Vector2(28.0, 24.0)
	elif apriltag_mount_variant == "west_wall":
		tag_pose_in = Vector2(maxf(_wall_x0 + 0.1, 1.1), 39.0)
	else:
		tag_pose_in = _nominal_tag_pose_in


func _sample_g02_shift(rng: RandomNumberGenerator, tol_in: float, max_yaw_rad: float) -> Dictionary:
	if tol_in <= 0.0:
		return {"dx_in": 0.0, "dy_in": 0.0, "dyaw_rad": 0.0}
	return {
		"dx_in": rng.randf_range(-tol_in, tol_in),
		"dy_in": rng.randf_range(-tol_in, tol_in),
		"dyaw_rad": rng.randf_range(-max_yaw_rad, max_yaw_rad),
	}


func _recompute_physical_perturbations() -> void:
	var tol := clampf(g02_tolerance_in, 0.0, 1.0) if is_finite(g02_tolerance_in) else 0.0
	var rng := RandomNumberGenerator.new()
	rng.seed = (seed * 73856093) ^ 0x473032
	var max_yaw := deg_to_rad(2.5 * tol)

	var cd_shift := _sample_g02_shift(rng, tol, max_yaw)
	var pd_shift := _sample_g02_shift(rng, tol, max_yaw)
	var tire_shift := _sample_g02_shift(rng, tol, deg_to_rad(15.0) if tol > 0.0 else 0.0)
	var tag_shift := _sample_g02_shift(rng, tol, max_yaw)
	var flag_shift := _sample_g02_shift(rng, tol, max_yaw)

	var phys_barriers: Array[Dictionary] = []
	for b in barriers_in:
		var bid := str(b.get("id", ""))
		if tol > 0.0 and (bid == "center_divider" or bid == "pit_divider"):
			var sh := cd_shift if bid == "center_divider" else pd_shift
			var dx := float(sh["dx_in"])
			var dy := float(sh["dy_in"])
			var nx0 := float(b["x0"]) + dx
			var ny0 := float(b["y0"]) + dy
			var nx1 := float(b["x1"]) + dx
			var ny1 := float(b["y1"]) + dy
			var nb := _make_barrier(bid, str(b.get("kind", "divider")), nx0, ny0, nx1, ny1, float(b.get("height_in", 1.0)))
			nb["dyaw_rad"] = float(sh["dyaw_rad"])
			phys_barriers.append(nb)
		else:
			var nb2 := b.duplicate(true)
			nb2["dyaw_rad"] = 0.0
			phys_barriers.append(nb2)

	var phys_tag := tag_pose_in + Vector2(float(tag_shift["dx_in"]), float(tag_shift["dy_in"]))
	var phys_flag := flag_pose_in + Vector2(float(flag_shift["dx_in"]), float(flag_shift["dy_in"]))
	var phys_tire_off := Vector2(float(tire_shift["dx_in"]), float(tire_shift["dy_in"]))

	physical_perturbations = {
		"enabled": tol > 0.0,
		"tolerance_in": tol,
		"seed": seed,
		"center_divider": cd_shift,
		"pit_divider": pd_shift,
		"spare_tire_spawn": tire_shift,
		"tag_post": tag_shift,
		"flag_post": flag_shift,
		"physical_barriers_in": phys_barriers,
		"physical_tag_pose_in": phys_tag,
		"physical_flag_pose_in": phys_flag,
		"physical_blue_tire_offset_in": phys_tire_off,
	}
	_rebuild_barrier_geometry_cache(phys_barriers, tol > 0.0)


func _rebuild_barrier_geometry_cache(phys_barriers: Array[Dictionary], g02_active: bool) -> void:
	barriers_version = _next_barriers_version
	_next_barriers_version += 1
	_cached_nominal_barrier_polys = SensorSuite.barriers_to_polygons(barriers_in)
	var nom_slabs := SensorSuite.build_barrier_slabs(barriers_in)
	_cached_nominal_aabb_slab = nom_slabs["aabbs"]
	_cached_nominal_seg_slab = nom_slabs["segs"]
	if g02_active and not phys_barriers.is_empty():
		_cached_physical_barriers_ro = phys_barriers
		_cached_physical_barrier_polys = SensorSuite.barriers_to_polygons(phys_barriers)
		var phys_slabs := SensorSuite.build_barrier_slabs(phys_barriers)
		_cached_physical_aabb_slab = phys_slabs["aabbs"]
		_cached_physical_seg_slab = phys_slabs["segs"]
	else:
		_cached_physical_barriers_ro = barriers_in
		_cached_physical_barrier_polys = _cached_nominal_barrier_polys
		_cached_physical_aabb_slab = _cached_nominal_aabb_slab
		_cached_physical_seg_slab = _cached_nominal_seg_slab


func get_nominal_barrier_slabs() -> Dictionary:
	if _cached_nominal_aabb_slab.is_empty() and _cached_nominal_seg_slab.is_empty() and not barriers_in.is_empty():
		var sl := SensorSuite.build_barrier_slabs(barriers_in)
		_cached_nominal_aabb_slab = sl["aabbs"]
		_cached_nominal_seg_slab = sl["segs"]
	return {"aabbs": _cached_nominal_aabb_slab, "segs": _cached_nominal_seg_slab}


func get_physical_barrier_slabs() -> Dictionary:
	if g02_tolerance_in > 0.0 and physical_perturbations.has("physical_barriers_in"):
		if _cached_physical_aabb_slab.is_empty() and _cached_physical_seg_slab.is_empty():
			var sl := SensorSuite.build_barrier_slabs(get_physical_barriers_readonly())
			_cached_physical_aabb_slab = sl["aabbs"]
			_cached_physical_seg_slab = sl["segs"]
		return {"aabbs": _cached_physical_aabb_slab, "segs": _cached_physical_seg_slab}
	return get_nominal_barrier_slabs()


func get_nominal_barrier_polygons() -> Array[PackedVector2Array]:
	if _cached_nominal_barrier_polys.size() != barriers_in.size() and not barriers_in.is_empty():
		_cached_nominal_barrier_polys = SensorSuite.barriers_to_polygons(barriers_in)
	return _cached_nominal_barrier_polys


func get_physical_barrier_polygons() -> Array[PackedVector2Array]:
	if g02_tolerance_in > 0.0 and physical_perturbations.has("physical_barriers_in"):
		var raw: Array = physical_perturbations["physical_barriers_in"]
		if _cached_physical_barrier_polys.size() != raw.size():
			_cached_physical_barrier_polys = SensorSuite.barriers_to_polygons(raw)
		return _cached_physical_barrier_polys
	return get_nominal_barrier_polygons()


func get_physical_barriers_readonly() -> Array[Dictionary]:
	if g02_tolerance_in > 0.0 and physical_perturbations.has("physical_barriers_in"):
		if _cached_physical_barriers_ro.is_empty():
			var out: Array[Dictionary] = []
			for item in (physical_perturbations["physical_barriers_in"] as Array):
				if item is Dictionary:
					out.append(item as Dictionary)
			_cached_physical_barriers_ro = out
		return _cached_physical_barriers_ro
	return barriers_in


func get_physical_barriers_in() -> Array[Dictionary]:
	if g02_tolerance_in > 0.0 and physical_perturbations.has("physical_barriers_in"):
		var raw: Array = physical_perturbations["physical_barriers_in"]
		var out: Array[Dictionary] = []
		for item in raw:
			if item is Dictionary:
				out.append((item as Dictionary).duplicate(true))
		return out
	return barriers_in.duplicate(true)


func get_physical_tag_pose_in() -> Vector2:
	if g02_tolerance_in > 0.0 and physical_perturbations.has("physical_tag_pose_in"):
		return physical_perturbations["physical_tag_pose_in"] as Vector2
	return tag_pose_in


func get_physical_flag_pose_in() -> Vector2:
	if g02_tolerance_in > 0.0 and physical_perturbations.has("physical_flag_pose_in"):
		return physical_perturbations["physical_flag_pose_in"] as Vector2
	return flag_pose_in


func get_physical_blue_tire_offset_in() -> Vector2:
	if g02_tolerance_in > 0.0 and physical_perturbations.has("physical_blue_tire_offset_in"):
		return physical_perturbations["physical_blue_tire_offset_in"] as Vector2
	return Vector2.ZERO
