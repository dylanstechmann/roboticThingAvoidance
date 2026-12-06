class_name ArenaLayoutModel
extends RefCounted

const SAVE_SCHEMA := "arena-sim/save/1"
const VALID_KINDS: Array[String] = [
	"plush_single",
	"plush_guide",
	"plush_small",
	"human_disc",
	"tag_post",
	"flag_post",
	"pit_rail",
]

const KIND_DEFAULTS := {
	"plush_single": {"length_in": 5.0, "width_in": 4.2, "height_in": 4.0, "radius_in": 0.0},
	"plush_guide": {"length_in": 8.55, "width_in": 8.2, "height_in": 5.5, "radius_in": 0.0},
	"plush_small": {"length_in": 8.0, "width_in": 4.0, "height_in": 4.0, "radius_in": 0.0},
	"human_disc": {"length_in": 10.0, "width_in": 10.0, "height_in": 0.5, "radius_in": 5.0},
	"tag_post": {"length_in": 2.0, "width_in": 2.0, "height_in": 8.0, "radius_in": 0.0},
	"flag_post": {"length_in": 2.0, "width_in": 2.0, "height_in": 11.0, "radius_in": 0.0},
	"pit_rail": {"length_in": 10.0, "width_in": 1.0, "height_in": 1.5, "radius_in": 0.0},
}

var world_id: String = "world-ccw-line-sq-adv-align"
var divider_variant: String = "cad_1x1"
var wall_thickness_in: float = 1.0
var obstacle_preset: String = "world_default"
var seed: int = 100
var assigned_box: int = 1
var tag_pose_in: Vector2 = Vector2(28.0, 39.0)
var flag_pose_in: Vector2 = Vector2(30.0, 39.0)
var walls_inner_in: Rect2 = Rect2(1.0, 1.0, 94.0, 46.0)
var center_divider_in: Dictionary = {"x0": 44.0, "y0": 23.5, "x1": 80.0, "y1": 24.5}

var _items: Array[Dictionary] = []
var _next_seq: int = 1


static func from_world(world: RulesetWorld) -> ArenaLayoutModel:
	var model := ArenaLayoutModel.new()
	if world == null:
		return model
	model._apply_world_metadata(world)
	for obs in world.obstacles:
		var shape_id := str(obs.get("shape_id", "guide_plush"))
		var kind := "plush_guide"
		if shape_id == "single_plush":
			kind = "plush_single"
		elif shape_id == "small_toy":
			kind = "plush_small"
		var defs: Dictionary = KIND_DEFAULTS[kind]
		model.add_item({
			"id": str(obs.get("id", "")),
			"kind": kind,
			"cx_in": float(obs.get("cx_in", 0.0)),
			"cy_in": float(obs.get("cy_in", 0.0)),
			"yaw_rad": float(obs.get("yaw_rad", 0.0)),
			"length_in": float(obs.get("length_in", defs["length_in"])),
			"width_in": float(obs.get("width_in", defs["width_in"])),
			"height_in": float(obs.get("height_in", defs["height_in"])),
			"quadrant": str(obs.get("quadrant", "")),
			"lane": str(obs.get("lane", "")),
			"experimental_placeholder": bool(obs.get("experimental_placeholder", kind == "plush_small")),
		})
	return model


func _apply_world_metadata(world: RulesetWorld) -> void:
	world_id = world.world_id
	divider_variant = world.divider_variant
	wall_thickness_in = world.wall_thickness_in
	obstacle_preset = world.obstacle_preset
	seed = world.seed
	assigned_box = world.assigned_box
	tag_pose_in = world.tag_pose_in
	flag_pose_in = world.flag_pose_in
	walls_inner_in = world.walls_inner_in
	center_divider_in = world.center_divider_in.duplicate(true)


func corridor_y(side: String) -> Vector2:
	var y_lo := walls_inner_in.position.y
	var y_hi := walls_inner_in.position.y + walls_inner_in.size.y
	var cd_y0 := float(center_divider_in.get("y0", 23.5))
	var cd_y1 := float(center_divider_in.get("y1", 24.5))
	if side == "low":
		return Vector2(y_lo, cd_y0)
	if side == "high":
		return Vector2(cd_y1, y_hi)
	return Vector2(y_lo, y_hi)


func add_item(item: Dictionary) -> Dictionary:
	if not (item is Dictionary):
		return {"ok": false, "id": "", "item": {}, "error": "Item must be a Dictionary"}
	var norm_res := _normalize_item(item, _items)
	if not bool(norm_res.get("ok", false)):
		return {"ok": false, "id": "", "item": {}, "error": str(norm_res.get("error", "Invalid item"))}
	var normalized: Dictionary = norm_res["item"]
	_items.append(normalized)
	return {"ok": true, "id": str(normalized["id"]), "item": normalized.duplicate(true), "error": ""}


func update_item(id: String, patch: Dictionary) -> Dictionary:
	if not (patch is Dictionary):
		return {"ok": false, "id": "", "item": {}, "error": "Patch must be a Dictionary"}
	var idx := _find_index_by_id(id)
	if idx < 0:
		return {"ok": false, "id": "", "item": {}, "error": "Item '%s' not found" % id}

	var merged: Dictionary = _items[idx].duplicate(true)
	for k in patch.keys():
		var ks := str(k)
		if ks == "id" and str(patch[k]) != id:
			return {"ok": false, "id": "", "item": {}, "error": "Cannot rename item id via update_item"}
		merged[ks] = patch[k]
	if patch.has("yaw_deg") and not patch.has("yaw_rad"):
		if not _is_finite_number(patch["yaw_deg"]):
			return {"ok": false, "id": "", "item": {}, "error": "Field 'yaw_deg' must be finite"}
		merged["yaw_rad"] = deg_to_rad(float(patch["yaw_deg"]))
		merged.erase("yaw_deg")

	var other_items: Array[Dictionary] = []
	for j in range(_items.size()):
		if j != idx:
			other_items.append(_items[j])

	var norm_res := _normalize_item(merged, other_items)
	if not bool(norm_res.get("ok", false)):
		return {"ok": false, "id": "", "item": {}, "error": str(norm_res.get("error", "Invalid update"))}
	var normalized: Dictionary = norm_res["item"]
	_items[idx] = normalized
	return {"ok": true, "id": id, "item": normalized.duplicate(true), "error": ""}


func remove_item(id: String) -> bool:
	var idx := _find_index_by_id(id)
	if idx < 0:
		return false
	_items.remove_at(idx)
	return true


func get_items() -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	for it in _items:
		out.append(it.duplicate(true))
	return out


func snapshot_items() -> Dictionary:
	return {
		"items": get_items(),
		"next_seq": _next_seq,
	}


func restore_items_snapshot(snap: Dictionary) -> void:
	_items.clear()
	var raw_items: Variant = snap.get("items", [])
	if raw_items is Array:
		for it in (raw_items as Array):
			if it is Dictionary:
				_items.append((it as Dictionary).duplicate(true))
	_next_seq = maxi(1, int(snap.get("next_seq", _items.size() + 1)))


func get_item(id: String) -> Dictionary:
	var idx := _find_index_by_id(id)
	if idx < 0:
		return {}
	return _items[idx].duplicate(true)


func get_items_by_kind(kinds: Array[String]) -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	for it in _items:
		if str(it.get("kind", "")) in kinds:
			out.append(it.duplicate(true))
	return out


func get_plush_obstacles() -> Array[Dictionary]:
	return get_items_by_kind(["plush_single", "plush_guide", "plush_small"])


func get_human_discs() -> Array[Dictionary]:
	return get_items_by_kind(["human_disc"])


func get_pit_rails() -> Array[Dictionary]:
	return get_items_by_kind(["pit_rail"])


func get_tag_pose_in() -> Vector2:
	var tags := get_items_by_kind(["tag_post"])
	if not tags.is_empty():
		var last: Dictionary = tags[tags.size() - 1]
		return Vector2(float(last["cx_in"]), float(last["cy_in"]))
	return tag_pose_in


func get_flag_pose_in() -> Vector2:
	var flags := get_items_by_kind(["flag_post"])
	if not flags.is_empty():
		var last: Dictionary = flags[flags.size() - 1]
		return Vector2(float(last["cx_in"]), float(last["cy_in"]))
	return flag_pose_in


func corridor_clearance_warnings(cfg: RobotConfig) -> Array[Dictionary]:
	var robot_width_in := 10.0
	if cfg != null:
		robot_width_in = float(cfg.evaluate_gates().get("overall_width_in", 10.0))

	var warnings: Array[Dictionary] = []
	var cd_x0 := float(center_divider_in.get("x0", 44.0))
	var cd_x1 := float(center_divider_in.get("x1", 80.0))
	var cd_mid_y := 0.5 * (float(center_divider_in.get("y0", 23.5)) + float(center_divider_in.get("y1", 24.5)))
	var straight_x_lo := cd_x0 - 8.0
	var straight_x_hi := cd_x1 + 8.0

	var side_extents := {"low": [], "high": []}

	for it in _items:
		var kind := str(it.get("kind", ""))
		if not (kind in ["plush_guide", "plush_small", "human_disc", "pit_rail"]):
			continue
		var bounds := _item_xy_bounds(it)
		var ox0 := float(bounds["x0"])
		var ox1 := float(bounds["x1"])
		var oy0 := float(bounds["y0"])
		var oy1 := float(bounds["y1"])

		if ox1 < straight_x_lo or ox0 > straight_x_hi:
			continue

		var side := "low" if float(it["cy_in"]) < cd_mid_y else "high"
		var band := corridor_y(side)
		var gap_low := oy0 - band.x
		var gap_high := band.y - oy1
		var max_gap := maxf(gap_low, gap_high)

		side_extents[side].append({
			"id": str(it["id"]),
			"kind": kind,
			"x0": ox0,
			"x1": ox1,
			"y0": oy0,
			"y1": oy1,
		})

		if max_gap < robot_width_in:
			warnings.append({
				"type": "tight_corridor_gap",
				"severity": "warning",
				"item_id": str(it["id"]),
				"kind": kind,
				"side": side,
				"max_gap_in": snappedf(max_gap, 0.01),
				"gap_low_in": snappedf(gap_low, 0.01),
				"gap_high_in": snappedf(gap_high, 0.01),
				"required_width_in": snappedf(robot_width_in, 0.01),
				"message": "Corridor gap %.2f in < robot width %.2f in on %s side (%s)" % [
					max_gap, robot_width_in, side, str(it["id"])
				],
			})

	# Pairwise X-overlapping squeeze check inside each corridor
	for side in ["low", "high"]:
		var arr: Array = side_extents[side]
		var band := corridor_y(side)
		for i in range(arr.size()):
			for j in range(i + 1, arr.size()):
				var a: Dictionary = arr[i]
				var b: Dictionary = arr[j]
				if float(a["x1"]) + robot_width_in < float(b["x0"]) or float(b["x1"]) + robot_width_in < float(a["x0"]):
					continue
				var lo_item := a if float(a["y0"]) <= float(b["y0"]) else b
				var hi_item := b if lo_item == a else a
				var g_wall := float(lo_item["y0"]) - band.x
				var g_mid := float(hi_item["y0"]) - float(lo_item["y1"])
				var g_div := band.y - float(hi_item["y1"])
				var best_pair_gap := maxf(g_wall, maxf(g_mid, g_div))
				if best_pair_gap < robot_width_in:
					warnings.append({
						"type": "paired_corridor_squeeze",
						"severity": "warning",
						"item_id": "%s+%s" % [str(a["id"]), str(b["id"])],
						"kind": "corridor_pair",
						"side": side,
						"max_gap_in": snappedf(best_pair_gap, 0.01),
						"required_width_in": snappedf(robot_width_in, 0.01),
						"message": "Paired gap %.2f in < robot width %.2f in between %s and %s on %s side" % [
							best_pair_gap, robot_width_in, str(a["id"]), str(b["id"]), side
						],
					})

	return warnings


func export_save_v1(meta: Dictionary = {}) -> Dictionary:
	var serialized_items: Array = []
	for it in _items:
		serialized_items.append({
			"id": str(it["id"]),
			"kind": str(it["kind"]),
			"cx_in": float(it["cx_in"]),
			"cy_in": float(it["cy_in"]),
			"yaw_rad": float(it["yaw_rad"]),
			"length_in": float(it["length_in"]),
			"width_in": float(it["width_in"]),
			"radius_in": float(it.get("radius_in", 0.0)),
			"height_in": float(it.get("height_in", 0.0)),
			"side": str(it.get("side", "low")),
			"quadrant": str(it.get("quadrant", "")),
			"lane": str(it.get("lane", "")),
			"experimental_placeholder": bool(it.get("experimental_placeholder", false)),
		})

	var out := {
		"schema": SAVE_SCHEMA,
		"world_id": world_id,
		"divider_variant": divider_variant,
		"wall_thickness_in": wall_thickness_in,
		"obstacle_preset": obstacle_preset,
		"seed": seed,
		"assigned_box": assigned_box,
		"tag_pose_in": [tag_pose_in.x, tag_pose_in.y],
		"flag_pose_in": [flag_pose_in.x, flag_pose_in.y],
		"items": serialized_items,
	}

	if meta.has("robot_config"):
		var rc: Variant = meta["robot_config"]
		if rc is RobotConfig:
			out["robot_config"] = (rc as RobotConfig).to_dict()
		elif rc is Dictionary:
			out["robot_config"] = (rc as Dictionary).duplicate(true)

	for mk in meta.keys():
		var mks := str(mk)
		if mks == "robot_config" or out.has(mks):
			continue
		out[mks] = meta[mk]

	return out


func import_save_v1(data: Dictionary, catalog: ArenaCatalog) -> Dictionary:
	if catalog == null or not catalog.is_valid():
		return _import_err("ArenaCatalog must be valid")
	if not (data is Dictionary):
		return _import_err("Save payload must be a Dictionary")
	if str(data.get("schema", "")) != SAVE_SCHEMA:
		return _import_err("Unexpected save schema '%s' (expected '%s')" % [str(data.get("schema", "")), SAVE_SCHEMA])

	if not data.has("world_id") or not (data["world_id"] is String):
		return _import_err("Save missing valid 'world_id'")
	var cand_world_id := str(data["world_id"])
	if not catalog.has_world(cand_world_id):
		return _import_err("Unknown world_id '%s'" % cand_world_id)

	var cand_div := str(data.get("divider_variant", divider_variant))
	var valid_divs := RulesetWorld.list_divider_variants(catalog)
	if not (cand_div in valid_divs):
		return _import_err("Unknown divider_variant '%s'" % cand_div)

	var cand_wall_v: Variant = data.get("wall_thickness_in", wall_thickness_in)
	if not _is_finite_number(cand_wall_v):
		return _import_err("Invalid 'wall_thickness_in'")
	var cand_wall := float(cand_wall_v)
	if cand_wall <= 0.0 or cand_wall > 4.0:
		return _import_err("Field 'wall_thickness_in' must be in (0, 4]")

	var cand_seed_v: Variant = data.get("seed", seed)
	if not _is_valid_int(cand_seed_v):
		return _import_err("Field 'seed' must be an integer")
	var cand_seed := int(roundf(float(cand_seed_v)))

	var cand_box_v: Variant = data.get("assigned_box", assigned_box)
	if not _is_valid_int(cand_box_v):
		return _import_err("Field 'assigned_box' must be an integer")
	var cand_box := int(roundf(float(cand_box_v)))
	if cand_box < 1 or cand_box > 3:
		return _import_err("Field 'assigned_box' must be in 1..3")

	if not data.has("items") or not (data["items"] is Array):
		return _import_err("Save missing 'items' array")
	var raw_items: Array = data["items"]
	var cand_items: Array[Dictionary] = []
	for raw_it in raw_items:
		if not (raw_it is Dictionary):
			return _import_err("Each save item must be a Dictionary")
		var norm_res := _normalize_item(raw_it as Dictionary, cand_items)
		if not bool(norm_res.get("ok", false)):
			return _import_err("Invalid item in save: %s" % str(norm_res.get("error", "")))
		cand_items.append(norm_res["item"])

	var parsed_cfg: RobotConfig = null
	if data.has("robot_config"):
		var rc_val: Variant = data["robot_config"]
		if not (rc_val is Dictionary):
			return _import_err("Field 'robot_config' must be a Dictionary")
		var cfg_res := RobotConfig.from_dict(rc_val as Dictionary, catalog)
		if not bool(cfg_res.get("ok", false)):
			return _import_err("Invalid 'robot_config': %s" % str(cfg_res.get("error", "")))
		parsed_cfg = cfg_res.get("config", null) as RobotConfig

	var cand_preset := str(data.get("obstacle_preset", "world_default")).strip_edges().to_lower()
	if not (cand_preset in RulesetWorld.VALID_OBSTACLE_PRESETS):
		return _import_err("Unknown obstacle_preset '%s'" % cand_preset)

	var rebuilt_world := RulesetWorld.build(catalog, cand_world_id, cand_div, cand_wall, cand_seed, cand_preset)
	if rebuilt_world == null:
		return _import_err("Failed to rebuild RulesetWorld '%s'" % cand_world_id)
	rebuilt_world.assigned_box = cand_box

	var cand_tag_pose := rebuilt_world.tag_pose_in
	if data.has("tag_pose_in"):
		var tp_res := _parse_vec2_pair(data["tag_pose_in"], "tag_pose_in")
		if not bool(tp_res["ok"]):
			return _import_err(str(tp_res["error"]))
		cand_tag_pose = tp_res["value"]

	var cand_flag_pose := rebuilt_world.flag_pose_in
	if data.has("flag_pose_in"):
		var fp_res := _parse_vec2_pair(data["flag_pose_in"], "flag_pose_in")
		if not bool(fp_res["ok"]):
			return _import_err(str(fp_res["error"]))
		cand_flag_pose = fp_res["value"]

	# Commit atomically
	_apply_world_metadata(rebuilt_world)
	assigned_box = cand_box
	tag_pose_in = cand_tag_pose
	flag_pose_in = cand_flag_pose
	_items = cand_items

	return {
		"ok": true,
		"error": "",
		"robot_config": parsed_cfg,
		"world": rebuilt_world,
	}


static func _import_err(msg: String) -> Dictionary:
	return {
		"ok": false,
		"error": msg,
		"robot_config": null,
		"world": null,
	}


func _find_index_by_id(id: String) -> int:
	for i in range(_items.size()):
		if str(_items[i].get("id", "")) == id:
			return i
	return -1


func _normalize_item(raw: Dictionary, existing: Array[Dictionary]) -> Dictionary:
	var kind_val: Variant = raw.get("kind", null)
	if not (kind_val is String) or not (str(kind_val) in VALID_KINDS):
		return {"ok": false, "error": "Unsupported item kind '%s'" % str(kind_val)}
	var kind := str(kind_val)
	var defs: Dictionary = KIND_DEFAULTS[kind]

	var cx_v: Variant = raw.get("cx_in", raw.get("cx", null))
	var cy_v: Variant = raw.get("cy_in", raw.get("cy", null))
	if not _is_finite_number(cx_v) or not _is_finite_number(cy_v):
		return {"ok": false, "error": "Item cx_in and cy_in must be finite numbers"}
	var cx := float(cx_v)
	var cy := float(cy_v)

	var yaw := 0.0
	if raw.has("yaw_rad"):
		if not _is_finite_number(raw["yaw_rad"]):
			return {"ok": false, "error": "Item yaw_rad must be finite"}
		yaw = float(raw["yaw_rad"])
	elif raw.has("yaw_deg"):
		if not _is_finite_number(raw["yaw_deg"]):
			return {"ok": false, "error": "Item yaw_deg must be finite"}
		yaw = deg_to_rad(float(raw["yaw_deg"]))

	var len_v: Variant = raw.get("length_in", float(defs["length_in"]))
	var wid_v: Variant = raw.get("width_in", float(defs["width_in"]))
	if not _is_finite_number(len_v) or not _is_finite_number(wid_v):
		return {"ok": false, "error": "Item length_in and width_in must be finite"}
	var len_in := float(len_v)
	var wid_in := float(wid_v)
	if len_in <= 0.0 or wid_in <= 0.0:
		return {"ok": false, "error": "Item dimensions must be > 0"}

	var rad_v: Variant = raw.get("radius_in", float(defs["radius_in"]))
	if not _is_finite_number(rad_v):
		return {"ok": false, "error": "Item radius_in must be finite"}
	var rad_in := float(rad_v)
	if kind == "human_disc":
		if rad_in <= 0.0:
			rad_in = 0.5 * maxf(len_in, wid_in)
		len_in = 2.0 * rad_in
		wid_in = 2.0 * rad_in

	var hgt_v: Variant = raw.get("height_in", float(defs["height_in"]))
	if not _is_finite_number(hgt_v):
		return {"ok": false, "error": "Item height_in must be finite"}
	var height_in := float(hgt_v)
	if height_in <= 0.0 or height_in > 120.0:
		return {"ok": false, "error": "Item height_in must be in (0, 120]"}

	var item_id := str(raw.get("id", "")).strip_edges()
	if item_id.is_empty():
		item_id = _allocate_id(kind, existing)
	for other in existing:
		if str(other.get("id", "")) == item_id:
			return {"ok": false, "error": "Duplicate item id '%s'" % item_id}

	var cd_mid_y := 0.5 * (float(center_divider_in.get("y0", 23.5)) + float(center_divider_in.get("y1", 24.5)))
	var side := "low" if cy < cd_mid_y else "high"
	if cx < 28.0:
		side = "pit"

	return {
		"ok": true,
		"item": {
			"id": item_id,
			"kind": kind,
			"cx_in": cx,
			"cy_in": cy,
			"yaw_rad": yaw,
			"length_in": len_in,
			"width_in": wid_in,
			"radius_in": rad_in,
			"height_in": height_in,
			"side": side,
			"quadrant": str(raw.get("quadrant", "")),
			"lane": str(raw.get("lane", "")),
			"experimental_placeholder": bool(raw.get("experimental_placeholder", kind == "plush_small")),
		},
	}


func _allocate_id(kind: String, existing: Array[Dictionary]) -> String:
	while true:
		var cand := "%s_%d" % [kind, _next_seq]
		_next_seq += 1
		var clash := false
		for it in existing:
			if str(it.get("id", "")) == cand:
				clash = true
				break
		if not clash:
			return cand
	return "%s_item" % kind


static func _item_xy_bounds(it: Dictionary) -> Dictionary:
	var kind := str(it.get("kind", ""))
	var cx := float(it.get("cx_in", 0.0))
	var cy := float(it.get("cy_in", 0.0))
	if kind == "human_disc":
		var r := float(it.get("radius_in", 5.0))
		return {"x0": cx - r, "x1": cx + r, "y0": cy - r, "y1": cy + r}
	var pts := RulesetWorld.obstacle_footprint(
		float(it.get("length_in", 8.55)),
		float(it.get("width_in", 8.2)),
		cx,
		cy,
		float(it.get("yaw_rad", 0.0))
	)
	var x0 := INF
	var x1 := -INF
	var y0 := INF
	var y1 := -INF
	for p in pts:
		x0 = minf(x0, p.x)
		x1 = maxf(x1, p.x)
		y0 = minf(y0, p.y)
		y1 = maxf(y1, p.y)
	return {"x0": x0, "x1": x1, "y0": y0, "y1": y1}


static func _parse_vec2_pair(val: Variant, label: String) -> Dictionary:
	if val is Vector2:
		var v: Vector2 = val
		if not is_finite(v.x) or not is_finite(v.y):
			return {"ok": false, "error": "Field '%s' must be finite" % label}
		return {"ok": true, "value": v}
	if val is Array:
		var arr: Array = val
		if arr.size() < 2 or not _is_finite_number(arr[0]) or not _is_finite_number(arr[1]):
			return {"ok": false, "error": "Field '%s' must be [x, y] finite numbers" % label}
		return {"ok": true, "value": Vector2(float(arr[0]), float(arr[1]))}
	return {"ok": false, "error": "Field '%s' must be [x, y]" % label}


static func _is_finite_number(val: Variant) -> bool:
	var t := typeof(val)
	if t != TYPE_FLOAT and t != TYPE_INT:
		return false
	return is_finite(float(val))


static func _is_valid_int(val: Variant) -> bool:
	var t := typeof(val)
	if t == TYPE_INT:
		return true
	if t == TYPE_FLOAT:
		var fv := float(val)
		return is_finite(fv) and absf(fv - roundf(fv)) < 1e-6
	return false
