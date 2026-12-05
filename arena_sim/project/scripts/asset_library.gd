class_name AssetLibrary
extends RefCounted

const DEFAULT_MANIFEST_PATH := "res://data/assets-manifest.json"
const EXPECTED_MANIFEST_SCHEMA := "arena-sim/assets-manifest/1"
const DEFAULT_LOD_DISTANCES: Array[float] = [0.0, 10.0, 22.0]
const VALID_VISUAL_TIERS: Array[String] = ["tier1", "tier0"]
const VALID_QUALITY_TIERS: Array[String] = ["low", "medium", "high"]

var manifest_path: String = DEFAULT_MANIFEST_PATH
var manifest_schema: String = ""
var default_lod_distances_m: Array[float] = [0.0, 10.0, 22.0]
var visual_tier: String = "tier1"

var _manifest_assets: Dictionary = {}
var _scene_cache: Dictionary = {}
var _ao_material_cache: Dictionary = {}
var _tier0_material_cache: Dictionary = {}


func _init(p_manifest_path: String = DEFAULT_MANIFEST_PATH) -> void:
	reload_manifest(p_manifest_path)


static func normalize_visual_tier(tier: String) -> String:
	var clean := tier.strip_edges().to_lower()
	if clean == "tier0" or clean == "0" or clean == "blockout":
		return "tier0"
	return "tier1"


static func normalize_quality_tier(tier: String) -> String:
	var clean := tier.strip_edges().to_lower()
	if clean == "med":
		clean = "medium"
	if VALID_QUALITY_TIERS.has(clean):
		return clean
	return "medium"


func set_visual_tier(tier: String) -> String:
	visual_tier = normalize_visual_tier(tier)
	return visual_tier


func get_visual_tier() -> String:
	return visual_tier


func get_tier1_loaded_count() -> int:
	return _scene_cache.size()


func get_manifest_schema() -> String:
	return manifest_schema


func get_total_tier1_bytes() -> int:
	var total := 0
	for k in _manifest_assets.keys():
		var entry: Variant = _manifest_assets[k]
		if entry is Dictionary:
			total += int((entry as Dictionary).get("tier1_bytes", 0))
	return total


func reload_manifest(p_manifest_path: String = "") -> int:
	if not p_manifest_path.is_empty():
		if p_manifest_path != manifest_path:
			clear_cache()
		manifest_path = p_manifest_path
	_manifest_assets.clear()
	manifest_schema = ""
	default_lod_distances_m = DEFAULT_LOD_DISTANCES.duplicate()
	if not FileAccess.file_exists(manifest_path):
		return 0
	var raw := FileAccess.get_file_as_string(manifest_path)
	if raw.is_empty():
		return 0
	var parsed: Variant = JSON.parse_string(raw)
	if parsed is Dictionary:
		var d: Dictionary = parsed
		manifest_schema = str(d.get("schema", ""))
		if not manifest_schema.is_empty() and manifest_schema != EXPECTED_MANIFEST_SCHEMA:
			return 0
		var parsed_dists := _parse_lod_distances(d.get("lod_distances_m", null))
		if parsed_dists.size() == 3:
			default_lod_distances_m = parsed_dists
		if d.get("assets", null) is Dictionary:
			_manifest_assets = (d["assets"] as Dictionary).duplicate(true)
	return _manifest_assets.size()


func clear_cache() -> void:
	_scene_cache.clear()
	_ao_material_cache.clear()
	_tier0_material_cache.clear()


func get_manifest_entry(asset_id: String) -> Dictionary:
	if _manifest_assets.has(asset_id):
		return (_manifest_assets[asset_id] as Dictionary).duplicate(true)
	return {}


func has_tier1_asset(asset_id: String) -> bool:
	if not _manifest_assets.has(asset_id):
		return false
	var entry: Dictionary = _manifest_assets[asset_id]
	var glb_val: Variant = entry.get("tier1_glb", null)
	if not (glb_val is String):
		return false
	var glb_path := str(glb_val).strip_edges()
	if glb_path.is_empty():
		return false
	return ResourceLoader.exists(glb_path) or FileAccess.file_exists(glb_path)


func get_tier1_asset_ids() -> Array[String]:
	var ids: Array[String] = []
	for k in _manifest_assets.keys():
		var aid := str(k)
		if has_tier1_asset(aid):
			ids.append(aid)
	ids.sort()
	return ids


func preload_tier1_assets() -> int:
	var loaded := 0
	for aid in get_tier1_asset_ids():
		if _load_tier1_scene(aid) != null:
			loaded += 1
	return loaded


func instantiate_visual(
	asset_id: String,
	fallback_size_m: Vector3,
	fallback_color: Color,
	quality_tier: String = "medium",
	shape_hint: String = "",
	roughness: float = 0.55,
	metallic: float = 0.08
) -> Node3D:
	var safe_size := Vector3(
		maxf(0.001, absf(fallback_size_m.x) if is_finite(fallback_size_m.x) else 0.1),
		maxf(0.001, absf(fallback_size_m.y) if is_finite(fallback_size_m.y) else 0.1),
		maxf(0.001, absf(fallback_size_m.z) if is_finite(fallback_size_m.z) else 0.1)
	)

	if normalize_visual_tier(visual_tier) == "tier1" and has_tier1_asset(asset_id):
		var packed := _load_tier1_scene(asset_id)
		if packed != null:
			var inst := packed.instantiate()
			if inst is Node3D:
				var model_root := inst as Node3D
				_strip_physics_nodes(model_root)
				_apply_baked_vertex_ao(asset_id, model_root, fallback_color)

				var entry: Dictionary = _manifest_assets.get(asset_id, {})
				var lod_dists := _parse_lod_distances(entry.get("lod_distances_m", null))
				if lod_dists.size() != 3:
					lod_dists = default_lod_distances_m.duplicate()

				var wrapper := Node3D.new()
				wrapper.name = "Tier1Visual_%s" % asset_id
				wrapper.set_meta("visual_tier", "tier1")
				wrapper.set_meta("asset_id", asset_id)
				wrapper.set_meta("tier1_visual_root", true)
				wrapper.set_meta("lod_distances_m", lod_dists)
				wrapper.set_meta("preserve_radial_symmetry", bool(entry.get("preserve_radial_symmetry", false)))

				var fit_pivot := Node3D.new()
				fit_pivot.name = "FitPivot"
				wrapper.add_child(fit_pivot)
				fit_pivot.add_child(model_root)

				var refit_target := Vector3.ZERO if fallback_size_m == Vector3.ZERO else safe_size
				refit_visual(wrapper, refit_target)
				apply_lod_tier_to_subtree(wrapper, quality_tier)
				return wrapper
			elif inst != null:
				inst.free()

	return _instantiate_tier0_procedural(
		asset_id,
		safe_size,
		fallback_color,
		shape_hint,
		roughness,
		metallic
	)


func _load_tier1_scene(asset_id: String) -> PackedScene:
	if _scene_cache.has(asset_id):
		return _scene_cache[asset_id] as PackedScene
	if not has_tier1_asset(asset_id):
		return null
	var entry: Dictionary = _manifest_assets[asset_id]
	var glb_path := str(entry.get("tier1_glb", "")).strip_edges()
	var loaded := ResourceLoader.load(glb_path)
	if loaded is PackedScene:
		var packed := loaded as PackedScene
		_scene_cache[asset_id] = packed
		return packed
	return null


func _instantiate_tier0_procedural(
	asset_id: String,
	size_m: Vector3,
	color: Color,
	shape_hint: String,
	roughness: float,
	metallic: float
) -> Node3D:
	var wrapper := Node3D.new()
	wrapper.name = "Tier0Visual_%s" % asset_id
	wrapper.set_meta("visual_tier", "tier0")
	wrapper.set_meta("asset_id", asset_id)

	var hint := shape_hint.strip_edges().to_lower()
	if hint.is_empty():
		hint = _infer_shape_hint(asset_id)

	var mi := MeshInstance3D.new()
	mi.name = "ProceduralMesh"
	var mat := _get_tier0_material(color, roughness, metallic)

	if hint == "cylinder":
		var cyl := CylinderMesh.new()
		var r := 0.5 * minf(size_m.x, size_m.z)
		cyl.top_radius = r
		cyl.bottom_radius = r
		cyl.height = size_m.y
		cyl.radial_segments = 24
		cyl.rings = 1
		mi.mesh = cyl
		mi.position = Vector3(0.0, size_m.y * 0.5, 0.0)
	elif hint == "sphere":
		var sph := SphereMesh.new()
		var r := 0.5 * size_m.y
		sph.radius = r
		sph.height = size_m.y
		sph.radial_segments = 16
		sph.rings = 8
		mi.mesh = sph
		mi.scale = Vector3(size_m.x / maxf(1e-4, size_m.y), 1.0, size_m.z / maxf(1e-4, size_m.y))
		mi.position = Vector3(0.0, size_m.y * 0.5, 0.0)
	elif hint == "torus":
		var tor := TorusMesh.new()
		var outer_r := 0.5 * maxf(size_m.x, size_m.z)
		var inner_r := outer_r * 0.58
		tor.outer_radius = outer_r
		tor.inner_radius = inner_r
		tor.rings = 24
		tor.ring_segments = 12
		mi.mesh = tor
		var raw_h := maxf(1e-4, outer_r - inner_r)
		mi.scale = Vector3(1.0, size_m.y / raw_h, 1.0)
		mi.position = Vector3(0.0, size_m.y * 0.5, 0.0)
	else:
		var box := BoxMesh.new()
		box.size = size_m
		mi.mesh = box
		mi.position = Vector3(0.0, size_m.y * 0.5, 0.0)

	mi.material_override = mat
	wrapper.add_child(mi)
	return wrapper


func _infer_shape_hint(asset_id: String) -> String:
	var low := asset_id.to_lower()
	if low.contains("tire"):
		return "torus"
	if low.contains("caster"):
		return "sphere"
	if low.contains("round") or low.contains("wheel") or low.contains("human") or low.contains("motor"):
		return "cylinder"
	return "box"


func _get_tier0_material(color: Color, roughness: float, metallic: float) -> StandardMaterial3D:
	var r := clampf(roughness, 0.05, 1.0)
	var m := clampf(metallic, 0.0, 1.0)
	var key := "%s|%.3f|%.3f" % [color.to_html(true), r, m]
	if _tier0_material_cache.has(key):
		return _tier0_material_cache[key] as StandardMaterial3D
	var mat := StandardMaterial3D.new()
	mat.albedo_color = color
	mat.roughness = r
	mat.metallic = m
	mat.vertex_color_use_as_albedo = false
	_tier0_material_cache[key] = mat
	return mat


static func refit_visual(wrapper: Node3D, target_size_m: Vector3) -> void:
	if wrapper == null:
		return
	var fit_pivot := wrapper.get_node_or_null("FitPivot") as Node3D
	if fit_pivot == null:
		return

	fit_pivot.position = Vector3.ZERO
	fit_pivot.rotation = Vector3.ZERO
	fit_pivot.scale = Vector3.ONE

	var aabb := _compute_reference_aabb(fit_pivot)
	if aabb.size.x <= 1e-4 or aabb.size.y <= 1e-4 or aabb.size.z <= 1e-4:
		return

	var preserve_radial := bool(wrapper.get_meta("preserve_radial_symmetry", false))
	var fit_scale := Vector3.ONE
	if (
		is_finite(target_size_m.x)
		and is_finite(target_size_m.y)
		and is_finite(target_size_m.z)
		and target_size_m.x > 0.001
		and target_size_m.y > 0.001
		and target_size_m.z > 0.001
	):
		if preserve_radial:
			var radial_scale := minf(target_size_m.x, target_size_m.z) / aabb.size.z
			fit_scale = Vector3(radial_scale, target_size_m.y / aabb.size.y, radial_scale)
		else:
			fit_scale = Vector3(
				target_size_m.x / aabb.size.x,
				target_size_m.y / aabb.size.y,
				target_size_m.z / aabb.size.z
			)

	var center_x := 0.0 if preserve_radial else (aabb.position.x + aabb.size.x * 0.5)
	var center_z := 0.0 if preserve_radial else (aabb.position.z + aabb.size.z * 0.5)
	var min_y := aabb.position.y

	fit_pivot.scale = fit_scale
	fit_pivot.position = Vector3(
		-center_x * fit_scale.x,
		-min_y * fit_scale.y,
		-center_z * fit_scale.z
	)


static func apply_lod_tier_to_subtree(root: Node, quality_tier: String) -> int:
	if root == null:
		return 0
	var norm_tier := normalize_quality_tier(quality_tier)
	var updated := 0
	var stack: Array[Node] = [root]
	while not stack.is_empty():
		var cur: Node = stack.pop_back()
		if cur is MeshInstance3D:
			var lod_slot := _resolve_lod_slot(str(cur.name))
			if lod_slot >= 0:
				var mi := cur as MeshInstance3D
				var dists := _resolve_lod_distances_for_node(mi)
				var d0: float = dists[0]
				var d1: float = dists[1]
				var d2: float = dists[2]
				mi.visibility_range_fade_mode = GeometryInstance3D.VISIBILITY_RANGE_FADE_DISABLED
				mi.visibility_range_begin_margin = 0.0
				mi.visibility_range_end_margin = 0.0
				if norm_tier == "high":
					if lod_slot == 0:
						mi.visible = true
						mi.visibility_range_begin = d0
						mi.visibility_range_end = d1
					elif lod_slot == 1:
						mi.visible = true
						mi.visibility_range_begin = d1
						mi.visibility_range_end = d2
					else:
						mi.visible = true
						mi.visibility_range_begin = d2
						mi.visibility_range_end = 100.0
				elif norm_tier == "medium":
					var med_split := maxf(d1 + 6.0, 16.0)
					if lod_slot == 0:
						mi.visible = false
						mi.visibility_range_begin = 0.0
						mi.visibility_range_end = 0.0
					elif lod_slot == 1:
						mi.visible = true
						mi.visibility_range_begin = 0.0
						mi.visibility_range_end = med_split
					else:
						mi.visible = true
						mi.visibility_range_begin = med_split
						mi.visibility_range_end = 80.0
				else:
					if lod_slot == 0 or lod_slot == 1:
						mi.visible = false
						mi.visibility_range_begin = 0.0
						mi.visibility_range_end = 0.0
					else:
						mi.visible = true
						mi.visibility_range_begin = 0.0
						mi.visibility_range_end = 60.0
				updated += 1
		for ch in cur.get_children():
			stack.append(ch)
	return updated


static func _parse_lod_distances(raw: Variant) -> Array[float]:
	var out: Array[float] = []
	if not (raw is Array) or (raw as Array).size() != 3:
		return out
	var arr := raw as Array
	var d0 := float(arr[0])
	var d1 := float(arr[1])
	var d2 := float(arr[2])
	if is_finite(d0) and is_finite(d1) and is_finite(d2) and d0 >= 0.0 and d1 > d0 and d2 > d1:
		out = [d0, d1, d2]
	return out


static func _resolve_lod_distances_for_node(node: Node) -> Array[float]:
	var cur: Node = node
	while cur != null:
		if cur.has_meta("lod_distances_m"):
			var parsed := _parse_lod_distances(cur.get_meta("lod_distances_m"))
			if parsed.size() == 3:
				return parsed
		cur = cur.get_parent()
	return DEFAULT_LOD_DISTANCES.duplicate()


static func _resolve_lod_slot(node_name: String) -> int:
	if node_name == "LOD0_High" or node_name.begins_with("LOD0_High"):
		return 0
	if node_name == "LOD1_Medium" or node_name.begins_with("LOD1_Medium"):
		return 1
	if node_name == "LOD2_Low" or node_name.begins_with("LOD2_Low"):
		return 2
	return -1


func _apply_baked_vertex_ao(asset_id: String, root: Node, tint_color: Color = Color.WHITE) -> void:
	var stack: Array[Node] = [root]
	while not stack.is_empty():
		var cur: Node = stack.pop_back()
		if cur is MeshInstance3D:
			var mi := cur as MeshInstance3D
			if mi.mesh != null:
				var surface_count := mi.mesh.get_surface_count()
				for s_idx in range(surface_count):
					var arrays := mi.mesh.surface_get_arrays(s_idx)
					var has_color := false
					if arrays.size() > Mesh.ARRAY_COLOR and arrays[Mesh.ARRAY_COLOR] != null:
						var cols: PackedColorArray = arrays[Mesh.ARRAY_COLOR]
						has_color = cols.size() > 0

					var base_mat := mi.get_active_material(s_idx)
					var is_plush_body := (
						(asset_id == "plush_vehicle_guide" or asset_id == "plush_vehicle_small")
						and base_mat != null
						and (base_mat.resource_name.contains("plush_orange") or base_mat.resource_name.contains("plush_gold"))
						and tint_color != Color.WHITE
					)
					var is_tintable := (base_mat != null and base_mat.resource_name.begins_with("PBR_tint")) or is_plush_body
					var mat_id_str := str(base_mat.get_instance_id()) if base_mat != null else "null"
					var tint_tag := tint_color.to_html(true) if is_tintable else "base"
					var cache_key := "%s|%s|%d|%s" % [asset_id, mat_id_str, 1 if has_color else 0, tint_tag]
					if has_color:
						if _ao_material_cache.has(cache_key):
							mi.set_surface_override_material(s_idx, _ao_material_cache[cache_key] as Material)
						elif base_mat is StandardMaterial3D:
							var dup := (base_mat as StandardMaterial3D).duplicate() as StandardMaterial3D
							dup.vertex_color_use_as_albedo = true
							if is_tintable:
								dup.albedo_color = tint_color
							if asset_id == "apriltag_flag_post" and dup.albedo_texture != null:
								dup.texture_filter = BaseMaterial3D.TEXTURE_FILTER_NEAREST_WITH_MIPMAPS
							_ao_material_cache[cache_key] = dup
							mi.set_surface_override_material(s_idx, dup)
						elif base_mat == null:
							var fallback := StandardMaterial3D.new()
							fallback.vertex_color_use_as_albedo = true
							if is_tintable:
								fallback.albedo_color = tint_color
							_ao_material_cache[cache_key] = fallback
							mi.set_surface_override_material(s_idx, fallback)
					else:
						# WebGL 2 guard: never leave vertex_color_use_as_albedo enabled without ARRAY_COLOR.
						if base_mat is StandardMaterial3D and ((base_mat as StandardMaterial3D).vertex_color_use_as_albedo or is_tintable):
							if _ao_material_cache.has(cache_key):
								mi.set_surface_override_material(s_idx, _ao_material_cache[cache_key] as Material)
							else:
								var safe_dup := (base_mat as StandardMaterial3D).duplicate() as StandardMaterial3D
								safe_dup.vertex_color_use_as_albedo = false
								if is_tintable:
									safe_dup.albedo_color = tint_color
								_ao_material_cache[cache_key] = safe_dup
								mi.set_surface_override_material(s_idx, safe_dup)
		for ch in cur.get_children():
			stack.append(ch)


static func _strip_physics_nodes(root: Node) -> void:
	var to_strip: Array[Node] = []
	var stack: Array[Node] = [root]
	while not stack.is_empty():
		var cur: Node = stack.pop_back()
		for ch in cur.get_children():
			stack.append(ch)
		if cur != root and (cur is CollisionShape3D or cur is CollisionPolygon3D or cur is PhysicsBody3D or cur is Area3D):
			to_strip.append(cur)

	for node in to_strip:
		if not is_instance_valid(node):
			continue
		var parent := node.get_parent()
		if parent != null and (node is PhysicsBody3D or node is Area3D):
			for ch in node.get_children():
				if ch is CollisionShape3D or ch is CollisionPolygon3D:
					continue
				node.remove_child(ch)
				parent.add_child(ch)
		if parent != null:
			parent.remove_child(node)
		node.free()


static func _compute_reference_aabb(ref_root: Node3D) -> AABB:
	var lod0: MeshInstance3D = null
	var all_meshes: Array[MeshInstance3D] = []
	var stack: Array[Node] = [ref_root]
	while not stack.is_empty():
		var cur: Node = stack.pop_back()
		if cur is MeshInstance3D:
			var mi := cur as MeshInstance3D
			if mi.mesh != null:
				all_meshes.append(mi)
				if _resolve_lod_slot(str(mi.name)) == 0 and lod0 == null:
					lod0 = mi
		for ch in cur.get_children():
			stack.append(ch)

	if lod0 != null:
		return _transformed_mesh_aabb(ref_root, lod0)
	if all_meshes.is_empty():
		return AABB()

	var combined := _transformed_mesh_aabb(ref_root, all_meshes[0])
	for i in range(1, all_meshes.size()):
		combined = combined.merge(_transformed_mesh_aabb(ref_root, all_meshes[i]))
	return combined


static func _transformed_mesh_aabb(ref_root: Node3D, mi: MeshInstance3D) -> AABB:
	var xf := Transform3D.IDENTITY
	var cur: Node = mi
	while cur != null and cur != ref_root:
		if cur is Node3D:
			xf = (cur as Node3D).transform * xf
		cur = cur.get_parent()
	var local_aabb := mi.mesh.get_aabb()
	var corners: Array[Vector3] = []
	for ix in [0.0, 1.0]:
		for iy in [0.0, 1.0]:
			for iz in [0.0, 1.0]:
				var c := local_aabb.position + Vector3(
					local_aabb.size.x * ix,
					local_aabb.size.y * iy,
					local_aabb.size.z * iz
				)
				corners.append(xf * c)
	var min_p := corners[0]
	var max_p := corners[0]
	for p in corners:
		min_p = min_p.min(p)
		max_p = max_p.max(p)
	return AABB(min_p, max_p - min_p)
