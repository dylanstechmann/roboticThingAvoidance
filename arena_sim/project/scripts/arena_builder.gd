class_name ArenaBuilder
extends Node3D

const IN_TO_M := 0.0254
const M_TO_IN := 1.0 / 0.0254
const ARENA_SURFACE_Y := 0.85
const BOARD_LENGTH_IN := 96.0
const BOARD_WIDTH_IN := 48.0
const BOARD_HALF_X_IN := 48.0
const BOARD_HALF_Y_IN := 24.0
const BOARD_THICKNESS_M := 0.0254

const LAYER_WORLD := 1
const LAYER_BARRIER := 2
const LAYER_ROBOT := 4
const LAYER_MECHANISM := 8
const LAYER_PLUSH := 16
const LAYER_HUMAN := 32
const LAYER_TIRE := 64

const TIRE_OD_M := 0.06818
const TIRE_ID_M := 0.04030
const TIRE_RADIUS_M := 0.03409
const TIRE_INNER_RADIUS_M := 0.02015
const TIRE_THICKNESS_M := 0.0276
const TIRE_MASS_KG := 0.078
const TIRE_SEGMENTS := 12
const TIRE_GROUND_MU := 0.65
const PLUSH_MASS_KG := 0.20

const RAIL_HEIGHT_M := 0.014
const RAIL_HALF_SPAN_M := 0.026
const RAIL_LENGTH_M := 0.11
const RAIL_WIDTH_M := 0.006

const COL_GRAY_WALL := Color(0.706, 0.745, 0.788, 1.0) # Glidden Winter Chill gray
const COL_BLACK_WALL := Color(0.133, 0.149, 0.176, 1.0) # Glidden Onyx black
const COL_PAINTED_WHITE := Color(0.835, 0.858, 0.886, 1.0) # Matte studio white painted pit/start boxes (zero highlight clipping)
const PIT_RACE_SPLIT_X_IN := 28.0
const VALID_LIGHTING_MOODS: Array[String] = ["studio_bright", "pit_contrast"]
const PLUSH_PALETTE := [
	Color(0.145, 0.388, 0.922, 1.0), # Police Blue (Melissa & Doug #9168)
	Color(0.910, 0.365, 0.149, 1.0), # Family-Car Orange
	Color(0.851, 0.176, 0.125, 1.0), # Fire-Truck Red
	Color(0.918, 0.702, 0.031, 1.0), # School-Bus Yellow
]

@export var auto_build_on_ready: bool = false
@export var physics_only: bool = false

var asset_library: AssetLibrary = AssetLibrary.new()

var _current_world: RulesetWorld = null
var _current_layout: ArenaLayoutModel = null
var _movable_plush: bool = true
var _physical_tires: bool = true
var _flag_up: bool = false

var _world_env: WorldEnvironment = null
var _sun_light: DirectionalLight3D = null
var _bay_lights: Array[OmniLight3D] = []
var _fill_light: OmniLight3D = null
var _lighting_mood: String = "studio_bright"
var _table_body: StaticBody3D = null
var _barrier_bodies: Array[StaticBody3D] = []
var _plush_bodies: Array[RigidBody3D] = []
var _human_bodies: Array[StaticBody3D] = []
var _pit_rail_bodies: Array[StaticBody3D] = []
var _pit_box_markers: Dictionary = {}
var _tag_post_nodes: Array[Node3D] = []
var _flag_post_node: Node3D = null
var _flag_arm_node: Node3D = null
var _red_tire: RigidBody3D = null
var _blue_tire: RigidBody3D = null
var _blue_tire_source_box: int = 1
var _assigned_pit_box: int = 1
var _active_pit_parked: bool = false
var _active_pit_border_mats: Array[StandardMaterial3D] = []
var _active_pit_accent_mats: Array[StandardMaterial3D] = []
var _active_pit_label: Label3D = null

var _mat_cache: Dictionary = {}

static var _proc_tex_ready: bool = false
static var _tex_plywood_albedo: ImageTexture = null
static var _tex_plywood_normal: ImageTexture = null
static var _tex_lumber_albedo: ImageTexture = null
static var _tex_lumber_normal: ImageTexture = null
static var _tex_concrete_albedo: ImageTexture = null
static var _tex_concrete_normal: ImageTexture = null
static var _tex_contact_shadow: ImageTexture = null


static func _hash2d(ix: int, iy: int, seed_v: int) -> float:
	var n: int = (ix * 374761393 + iy * 668265263 + seed_v * 1442695041) & 0x7fffffff
	n = ((n ^ (n >> 13)) * 1274126177) & 0x7fffffff
	return float((n ^ (n >> 16)) & 0xffff) / 65535.0


static func _value_noise_tiled(u: float, v: float, period_x: int, period_y: int, seed_v: int) -> float:
	var fx := u * float(period_x)
	var fy := v * float(period_y)
	var x0 := int(floor(fx))
	var y0 := int(floor(fy))
	var tx := fx - float(x0)
	var ty := fy - float(y0)
	tx = tx * tx * (3.0 - 2.0 * tx)
	ty = ty * ty * (3.0 - 2.0 * ty)
	var ix0 := posmod(x0, period_x)
	var ix1 := posmod(x0 + 1, period_x)
	var iy0 := posmod(y0, period_y)
	var iy1 := posmod(y0 + 1, period_y)
	var a := _hash2d(ix0, iy0, seed_v)
	var b := _hash2d(ix1, iy0, seed_v)
	var c := _hash2d(ix0, iy1, seed_v)
	var d := _hash2d(ix1, iy1, seed_v)
	return lerpf(lerpf(a, b, tx), lerpf(c, d, tx), ty)


static func clear_procedural_textures() -> void:
	_proc_tex_ready = false
	_tex_plywood_albedo = null
	_tex_plywood_normal = null
	_tex_lumber_albedo = null
	_tex_lumber_normal = null
	_tex_concrete_albedo = null
	_tex_concrete_normal = null
	_tex_contact_shadow = null


static func _ensure_procedural_textures() -> void:
	if _proc_tex_ready:
		return
	_proc_tex_ready = true

	# 1) Matte painted plywood track surface (charcoal wood grain + paint-roller stipple, GM2 App. B/E)
	var sz := 64
	var ply_alb := Image.create_empty(sz, sz, false, Image.FORMAT_RGBA8)
	var ply_hgt := Image.create_empty(sz, sz, false, Image.FORMAT_RGBA8)
	for py in range(sz):
		var v := float(py) / float(sz)
		for px in range(sz):
			var u := float(px) / float(sz)
			var grain := _value_noise_tiled(u, v, 4, 28, 17)
			var fine := _value_noise_tiled(u, v, 16, 48, 31)
			var stipple := _value_noise_tiled(u, v, 48, 48, 53)
			var h := clampf(0.50 + 0.24 * (grain - 0.5) + 0.14 * (fine - 0.5) + 0.10 * (stipple - 0.5), 0.0, 1.0)
			var lum := clampf(0.145 + 0.036 * (h - 0.5), 0.09, 0.22)
			ply_alb.set_pixel(px, py, Color(lum * 0.96, lum * 1.01, lum * 1.08, 1.0))
			ply_hgt.set_pixel(px, py, Color(h, h, h, 1.0))
	ply_alb.generate_mipmaps()
	ply_hgt.bump_map_to_normal_map(1.35)
	ply_hgt.generate_mipmaps()
	_tex_plywood_albedo = ImageTexture.create_from_image(ply_alb)
	_tex_plywood_normal = ImageTexture.create_from_image(ply_hgt)

	# 2) Painted 1x4 lumber grain (neutral tintable albedo + normal map for gray & black walls/dividers)
	var lum_alb := Image.create_empty(sz, sz, false, Image.FORMAT_RGBA8)
	var lum_hgt := Image.create_empty(sz, sz, false, Image.FORMAT_RGBA8)
	for py in range(sz):
		var v := float(py) / float(sz)
		for px in range(sz):
			var u := float(px) / float(sz)
			var g1 := _value_noise_tiled(u, v, 3, 24, 71)
			var g2 := _value_noise_tiled(u, v, 12, 48, 89)
			var h := clampf(0.50 + 0.30 * (g1 - 0.5) + 0.14 * (g2 - 0.5), 0.0, 1.0)
			var shade := clampf(0.95 + 0.10 * (h - 0.5), 0.86, 1.0)
			lum_alb.set_pixel(px, py, Color(shade, shade, shade, 1.0))
			lum_hgt.set_pixel(px, py, Color(h, h, h, 1.0))
	lum_alb.generate_mipmaps()
	lum_hgt.bump_map_to_normal_map(0.95)
	lum_hgt.generate_mipmaps()
	_tex_lumber_albedo = ImageTexture.create_from_image(lum_alb)
	_tex_lumber_normal = ImageTexture.create_from_image(lum_hgt)

	# 3) Troweled robotics lab concrete floor with subtle architectural expansion seams
	var con_alb := Image.create_empty(sz, sz, false, Image.FORMAT_RGBA8)
	var con_hgt := Image.create_empty(sz, sz, false, Image.FORMAT_RGBA8)
	for py in range(sz):
		var v := float(py) / float(sz)
		var seam_y := (py == 0 or py == sz - 1)
		for px in range(sz):
			var u := float(px) / float(sz)
			var seam := seam_y or (px == 0 or px == sz - 1)
			var m1 := _value_noise_tiled(u, v, 6, 6, 107)
			var m2 := _value_noise_tiled(u, v, 24, 24, 131)
			var m3 := _value_noise_tiled(u, v, 64, 64, 163)
			var h := clampf(0.50 + 0.24 * (m1 - 0.5) + 0.18 * (m2 - 0.5) + 0.10 * (m3 - 0.5), 0.0, 1.0)
			var base_v := 0.235 + 0.048 * (h - 0.5)
			if seam:
				base_v *= 0.78
				h *= 0.60
			con_alb.set_pixel(px, py, Color(base_v * 0.94, base_v * 0.99, base_v * 1.06, 1.0))
			con_hgt.set_pixel(px, py, Color(h, h, h, 1.0))
	con_alb.generate_mipmaps()
	con_hgt.bump_map_to_normal_map(0.85)
	con_hgt.generate_mipmaps()
	_tex_concrete_albedo = ImageTexture.create_from_image(con_alb)
	_tex_concrete_normal = ImageTexture.create_from_image(con_hgt)

	# 4) Soft radial contact shadow decal for grounded table feet and plush vehicles
	var sh_sz := 64
	var sh_img := Image.create_empty(sh_sz, sh_sz, false, Image.FORMAT_RGBA8)
	var half_s := 0.5 * float(sh_sz - 1)
	for py in range(sh_sz):
		var dy := (float(py) - half_s) / half_s
		for px in range(sh_sz):
			var dx := (float(px) - half_s) / half_s
			var r2 := dx * dx + dy * dy
			var alpha := clampf(exp(-3.4 * r2) * (1.0 - smoothstep(0.65, 1.0, sqrt(r2))), 0.0, 1.0)
			sh_img.set_pixel(px, py, Color(0.03, 0.04, 0.06, alpha * 0.58))
	sh_img.generate_mipmaps()
	_tex_contact_shadow = ImageTexture.create_from_image(sh_img)


func _ready() -> void:
	if auto_build_on_ready and _table_body == null:
		var catalog := ArenaCatalog.load_default()
		if catalog != null:
			var world := RulesetWorld.build(catalog, catalog.get_default_world_id())
			var layout := ArenaLayoutModel.from_world(world)
			rebuild_arena(world, layout, true, true)


static func arena_in_to_world(
	x_in: float,
	y_in: float,
	z_in: float = 0.0,
	surface_y: float = ARENA_SURFACE_Y
) -> Vector3:
	return Vector3(
		(x_in - BOARD_HALF_X_IN) * IN_TO_M,
		surface_y + z_in * IN_TO_M,
		-(y_in - BOARD_HALF_Y_IN) * IN_TO_M
	)


static func world_to_arena_in(
	world_pos: Vector3,
	surface_y: float = ARENA_SURFACE_Y
) -> Vector3:
	return Vector3(
		world_pos.x * M_TO_IN + BOARD_HALF_X_IN,
		-world_pos.z * M_TO_IN + BOARD_HALF_Y_IN,
		(world_pos.y - surface_y) * M_TO_IN
	)


func set_asset_library(lib: AssetLibrary) -> void:
	asset_library = lib if lib != null else AssetLibrary.new()


func get_asset_library() -> AssetLibrary:
	return asset_library


func set_physics_only(enabled: bool) -> void:
	physics_only = enabled


func set_visual_tier(tier: String) -> void:
	if asset_library == null:
		asset_library = AssetLibrary.new()
	asset_library.set_visual_tier(tier)
	if _current_world != null and _current_layout != null:
		rebuild_arena(_current_world, _current_layout, _movable_plush, _physical_tires)


func get_arena_surface_y() -> float:
	return ARENA_SURFACE_Y


func get_plush_bodies() -> Array[RigidBody3D]:
	return _plush_bodies.duplicate()


func apply_plush_noise(mass_scale: float, friction_scale: float) -> void:
	var m_sc := clampf(mass_scale, 0.25, 4.0) if is_finite(mass_scale) else 1.0
	var f_sc := clampf(friction_scale, 0.25, 3.0) if is_finite(friction_scale) else 1.0
	for body in _plush_bodies:
		if body == null or not is_instance_valid(body):
			continue
		body.mass = PLUSH_MASS_KG * m_sc
		if body.physics_material_override != null:
			body.physics_material_override.friction = clampf(0.55 * f_sc, 0.08, 1.5)


func get_live_plush_obstacles() -> Array[Dictionary]:
	var out: Array[Dictionary] = []
	var surf_y := get_arena_surface_y()
	for body in _plush_bodies:
		if body == null or not is_instance_valid(body) or not body.is_inside_tree():
			continue
		var p := world_to_arena_in(body.global_position, surf_y)
		var b := body.global_basis
		var yaw := atan2(-b.x.z, b.x.x)
		var item_id := str(body.get_meta("item_id", body.name))
		var kind := str(body.get_meta("plush_kind", "plush_guide"))
		var len_in := float(body.get_meta("length_in", 8.55))
		var wid_in := float(body.get_meta("width_in", 8.2))
		var hgt_in := float(body.get_meta("height_in", 5.5))
		out.append({
			"id": item_id,
			"kind": kind,
			"cx_in": p.x,
			"cy_in": p.y,
			"yaw_rad": yaw,
			"length_in": len_in,
			"width_in": wid_in,
			"height_in": hgt_in,
			"radius_in": 0.0,
			"side": "low" if p.y < 24.0 else "high",
		})
	return out


func get_red_tire() -> RigidBody3D:
	return _red_tire


func get_blue_tire() -> RigidBody3D:
	return _blue_tire


func get_blue_tire_source_box() -> int:
	return _blue_tire_source_box


func update_live_tire_properties(mass_g: float, ground_mu: float) -> void:
	var tire_mass_kg := clampf(mass_g * 0.001, 0.04, 0.25)
	var tire_mu := clampf(ground_mu, 0.1, 1.5)
	for tb in [_red_tire, _blue_tire]:
		if tb == null or not is_instance_valid(tb):
			continue
		tb.mass = tire_mass_kg
		tb.set_meta("tire_mass_g", tire_mass_kg * 1000.0)
		tb.set_meta("tire_ground_mu", tire_mu)
		if tb.physics_material_override == null:
			var pm := PhysicsMaterial.new()
			pm.bounce = 0.0
			tb.physics_material_override = pm
		tb.physics_material_override.friction = tire_mu
		tb.sleeping = false


func get_table_body() -> StaticBody3D:
	return _table_body


func get_barrier_bodies() -> Array[StaticBody3D]:
	return _barrier_bodies.duplicate()


func get_human_bodies() -> Array[StaticBody3D]:
	return _human_bodies.duplicate()


func get_pit_rail_bodies() -> Array[StaticBody3D]:
	return _pit_rail_bodies.duplicate()


func is_pit_fixture_enabled() -> bool:
	return true if _current_world == null else _current_world.pit_fixture_enabled


func get_physical_perturbations() -> Dictionary:
	return _current_world.physical_perturbations.duplicate(true) if _current_world != null else {}


func get_pit_box_markers() -> Dictionary:
	return _pit_box_markers.duplicate()


func get_assigned_pit_box() -> int:
	return _assigned_pit_box


func get_tag_post_nodes() -> Array[Node3D]:
	return _tag_post_nodes.duplicate()


func get_flag_post_node() -> Node3D:
	return _flag_post_node


func get_world_environment() -> WorldEnvironment:
	return _world_env


func get_sun_light() -> DirectionalLight3D:
	return _sun_light


func get_lighting_mood() -> String:
	return _lighting_mood


func set_lighting_mood(mood_id: String) -> bool:
	var key := mood_id.strip_edges().to_lower()
	if not (key in VALID_LIGHTING_MOODS):
		return false
	_lighting_mood = key
	_apply_lighting_mood()
	return true


func _apply_lighting_mood() -> void:
	if _world_env == null or not is_instance_valid(_world_env) or _world_env.environment == null:
		return
	var env := _world_env.environment
	if _lighting_mood == "pit_contrast":
		env.background_color = Color.html("#0e131b")
		env.ambient_light_energy = 0.34
		env.tonemap_exposure = 0.88
		env.glow_intensity = 0.34
		env.glow_bloom = 0.08
		if _sun_light != null and is_instance_valid(_sun_light):
			_sun_light.light_color = Color(1.0, 0.92, 0.82)
			_sun_light.light_energy = 1.48
		for bl in _bay_lights:
			if is_instance_valid(bl):
				bl.light_energy = 0.42
		if _fill_light != null and is_instance_valid(_fill_light):
			_fill_light.light_energy = 0.24
	else:
		env.background_color = Color.html("#1a2028")
		env.ambient_light_energy = 0.62
		env.tonemap_exposure = 0.96
		env.glow_intensity = 0.22
		env.glow_bloom = 0.04
		if _sun_light != null and is_instance_valid(_sun_light):
			_sun_light.light_color = Color(1.0, 0.96, 0.90)
			_sun_light.light_energy = 1.15
		for bl in _bay_lights:
			if is_instance_valid(bl):
				bl.light_energy = 0.72
		if _fill_light != null and is_instance_valid(_fill_light):
			_fill_light.light_energy = 0.36


func get_workshop_bounds() -> Dictionary:
	return {
		"min_x": -4.6,
		"max_x": 4.6,
		"min_z": -3.4,
		"max_z": 3.4,
		"floor_y": 0.0,
		"ceiling_y": 3.4,
		"table_half_x": 0.5 * BOARD_LENGTH_IN * IN_TO_M,
		"table_half_z": 0.5 * BOARD_WIDTH_IN * IN_TO_M,
		"table_top_y": ARENA_SURFACE_Y,
	}


func set_start_flag_up(up: bool) -> void:
	_flag_up = up
	if _flag_arm_node != null and is_instance_valid(_flag_arm_node):
		_flag_arm_node.rotation = Vector3(0.0, 0.0, 0.22 if _flag_up else -PI * 0.46)


func is_start_flag_up() -> bool:
	return _flag_up


func is_active_pit_box_parked() -> bool:
	return _active_pit_parked


func set_active_pit_box_parked(parked: bool) -> void:
	if _active_pit_parked == parked:
		return
	_active_pit_parked = parked
	var border_col := Color.html("#10b981") if parked else Color.html("#0ea5e9")
	var accent_col := Color.html("#34d399") if parked else Color.html("#38bdf8")
	var border_energy := 0.95 if parked else 0.75
	var accent_energy := 1.15 if parked else 0.95
	for mat in _active_pit_border_mats:
		if mat != null:
			mat.albedo_color = border_col
			mat.emission = border_col
			mat.emission_energy_multiplier = border_energy
	for mat in _active_pit_accent_mats:
		if mat != null:
			mat.albedo_color = border_col
			mat.emission = accent_col
			mat.emission_energy_multiplier = accent_energy
	if _active_pit_label != null and is_instance_valid(_active_pit_label):
		_active_pit_label.text = ("PARKED #%d" % _assigned_pit_box) if parked else ("TARGET #%d" % _assigned_pit_box)
		_active_pit_label.modulate = Color.html("#059669") if parked else Color.html("#0ea5e9")


func set_movable_plush(movable: bool) -> void:
	_movable_plush = movable
	for pb in _plush_bodies:
		if is_instance_valid(pb):
			pb.freeze_mode = RigidBody3D.FREEZE_MODE_STATIC
			pb.freeze = not movable
			if movable:
				pb.sleeping = false


func seat_red_tire_on_robot(robot: RobotRig3D) -> void:
	if _red_tire == null or not is_instance_valid(_red_tire) or robot == null or not is_instance_valid(robot):
		return
	var target_xf := Transform3D.IDENTITY
	if robot.has_pickup():
		target_xf = robot.get_tire_pocket_transform()
	else:
		var stage_pos := arena_in_to_world(6.0, 40.0, TIRE_THICKNESS_M * 0.5 * M_TO_IN)
		target_xf = Transform3D(Basis.IDENTITY, stage_pos)
	_red_tire.linear_velocity = Vector3.ZERO
	_red_tire.angular_velocity = Vector3.ZERO
	if _red_tire.is_inside_tree() and robot.is_inside_tree():
		_red_tire.global_transform = target_xf
		PhysicsServer3D.body_set_state(_red_tire.get_rid(), PhysicsServer3D.BODY_STATE_TRANSFORM, target_xf)
		PhysicsServer3D.body_set_state(_red_tire.get_rid(), PhysicsServer3D.BODY_STATE_LINEAR_VELOCITY, Vector3.ZERO)
		PhysicsServer3D.body_set_state(_red_tire.get_rid(), PhysicsServer3D.BODY_STATE_ANGULAR_VELOCITY, Vector3.ZERO)
	else:
		_red_tire.transform = target_xf


func rebuild_arena(
	world: RulesetWorld,
	layout: ArenaLayoutModel,
	movable_plush: bool,
	physical_tires: bool
) -> void:
	_clear_arena()

	if world == null:
		var catalog := ArenaCatalog.load_default()
		if catalog != null:
			world = RulesetWorld.build(catalog, catalog.get_default_world_id())
	if layout == null and world != null:
		layout = ArenaLayoutModel.from_world(world)

	_current_world = world
	_current_layout = layout
	_movable_plush = movable_plush
	_physical_tires = physical_tires
	if asset_library == null:
		asset_library = AssetLibrary.new()

	if not physics_only:
		_build_environment_and_lighting()
		_build_workshop_room()
	_build_table_and_surface(world)

	if world != null:
		_build_barriers(world)
		_build_pit_boxes_and_rails(world, layout)
	if world != null or layout != null:
		_build_tags_and_flag(world, layout)
	if layout != null:
		_build_plush_obstacles(layout, movable_plush)
		_build_human_discs(layout)
	if physical_tires and world != null:
		_build_physical_tires(world)

	set_start_flag_up(_flag_up)


func _clear_arena() -> void:
	_barrier_bodies.clear()
	_plush_bodies.clear()
	_human_bodies.clear()
	_pit_rail_bodies.clear()
	_pit_box_markers.clear()
	_tag_post_nodes.clear()
	_mat_cache.clear()
	_world_env = null
	_sun_light = null
	_bay_lights.clear()
	_fill_light = null
	_table_body = null
	_flag_post_node = null
	_flag_arm_node = null
	_red_tire = null
	_blue_tire = null
	_assigned_pit_box = 1
	_active_pit_parked = false
	_active_pit_border_mats.clear()
	_active_pit_accent_mats.clear()
	_active_pit_label = null

	for ch in get_children():
		remove_child(ch)
		ch.free()


func _build_environment_and_lighting() -> void:
	_ensure_procedural_textures()

	_world_env = WorldEnvironment.new()
	_world_env.name = "WorldEnvironment"
	var env := Environment.new()
	env.background_mode = Environment.BG_COLOR
	env.background_color = Color.html("#1a2028")

	# Studio workshop ProceduralSky IBL gives real metallic highlights on aluminum/steel/brass robot parts.
	var sky := Sky.new()
	var sky_mat := ProceduralSkyMaterial.new()
	sky_mat.sky_top_color = Color.html("#2c3c52")
	sky_mat.sky_horizon_color = Color.html("#7c8ea6")
	sky_mat.sky_curve = 0.22
	sky_mat.ground_bottom_color = Color.html("#1b212b")
	sky_mat.ground_horizon_color = Color.html("#465264")
	sky_mat.ground_curve = 0.28
	sky_mat.sun_angle_max = 22.0
	sky_mat.sun_curve = 0.24
	sky.sky_material = sky_mat
	env.sky = sky
	env.ambient_light_source = Environment.AMBIENT_SOURCE_SKY
	env.reflected_light_source = Environment.REFLECTION_SOURCE_SKY
	env.ambient_light_color = Color(0.68, 0.74, 0.82)
	env.ambient_light_sky_contribution = 0.72
	env.ambient_light_energy = 0.62
	env.tonemap_mode = Environment.TONE_MAPPER_ACES
	env.tonemap_exposure = 0.96
	env.glow_enabled = true
	env.glow_intensity = 0.22
	env.glow_bloom = 0.04
	env.ssao_enabled = false
	env.sdfgi_enabled = false
	_world_env.environment = env
	add_child(_world_env)

	_sun_light = DirectionalLight3D.new()
	_sun_light.name = "WorkshopKeyLight"
	_sun_light.light_color = Color(1.0, 0.96, 0.90)
	_sun_light.light_energy = 1.15
	_sun_light.rotation_degrees = Vector3(-54.0, 32.0, 0.0)
	_sun_light.shadow_enabled = true
	_sun_light.directional_shadow_mode = DirectionalLight3D.SHADOW_PARALLEL_2_SPLITS
	_sun_light.directional_shadow_max_distance = 11.5
	_sun_light.shadow_bias = 0.02
	_sun_light.shadow_normal_bias = 0.85
	_sun_light.shadow_blur = 1.6
	add_child(_sun_light)

	_bay_lights.clear()
	for lx in [-0.92, 0.92]:
		var bay_light := OmniLight3D.new()
		bay_light.name = "ShopBayLight_%s" % ("W" if lx < 0.0 else "E")
		bay_light.position = Vector3(lx, 2.68, 0.0)
		bay_light.light_color = Color(0.94, 0.97, 1.0)
		bay_light.light_energy = 0.72
		bay_light.omni_range = 7.8
		bay_light.shadow_enabled = false
		bay_light.set_meta("high_tier_shadow", true)
		add_child(bay_light)
		_bay_lights.append(bay_light)

	# Cool fill rim light on the pit-wall camera side to sculpt dark chassis & pit details cleanly.
	_fill_light = OmniLight3D.new()
	_fill_light.name = "ShopFillLight_S"
	_fill_light.position = Vector3(-1.35, 2.05, 2.35)
	_fill_light.light_color = Color(0.84, 0.91, 1.0)
	_fill_light.light_energy = 0.36
	_fill_light.omni_range = 6.5
	_fill_light.shadow_enabled = false
	add_child(_fill_light)
	_apply_lighting_mood()


func _build_workshop_room() -> void:
	var room := Node3D.new()
	room.name = "WorkshopRoom"
	add_child(room)

	# Lab concrete floor with procedural troweled grain + expansion seams (top face at y = 0.0)
	var floor_body := StaticBody3D.new()
	floor_body.name = "WorkshopFloor"
	floor_body.collision_layer = LAYER_WORLD
	floor_body.collision_mask = 0
	var f_cs := CollisionShape3D.new()
	var f_box := BoxShape3D.new()
	f_box.size = Vector3(10.0, 0.2, 8.0)
	f_cs.shape = f_box
	f_cs.position = Vector3(0.0, -0.1, 0.0)
	floor_body.add_child(f_cs)
	var f_vis := _make_box_mesh(Vector3(10.0, 0.2, 8.0), Color.WHITE, 0.84, 0.04)
	var f_mat := StandardMaterial3D.new()
	f_mat.albedo_color = Color.WHITE
	f_mat.albedo_texture = _tex_concrete_albedo
	f_mat.normal_enabled = true
	f_mat.normal_texture = _tex_concrete_normal
	f_mat.normal_scale = 0.55
	f_mat.roughness = 0.84
	f_mat.metallic = 0.04
	f_mat.uv1_triplanar = true
	f_mat.uv1_scale = Vector3(0.9, 0.9, 0.9)
	f_mat.vertex_color_use_as_albedo = false
	f_vis.material_override = f_mat
	f_vis.position = Vector3(0.0, -0.1, 0.0)
	floor_body.add_child(f_vis)
	room.add_child(floor_body)

	# 4 perimeter workshop walls (two-tone lab plaster upper + slate-blue wainscoting dado)
	var wall_specs := [
		["Wall_North", Vector3(0.0, 1.7, -3.7), Vector3(10.0, 3.4, 0.2)],
		["Wall_South", Vector3(0.0, 1.7, 3.7), Vector3(10.0, 3.4, 0.2)],
		["Wall_West", Vector3(-4.9, 1.7, 0.0), Vector3(0.2, 3.4, 7.6)],
		["Wall_East", Vector3(4.9, 1.7, 0.0), Vector3(0.2, 3.4, 7.6)],
	]
	for spec in wall_specs:
		var wb := StaticBody3D.new()
		wb.name = str(spec[0])
		wb.collision_layer = LAYER_WORLD
		wb.collision_mask = 0
		wb.position = spec[1]
		var wcs := CollisionShape3D.new()
		var wbox := BoxShape3D.new()
		wbox.size = spec[2]
		wcs.shape = wbox
		wb.add_child(wcs)
		var wvis := _make_box_mesh(spec[2], Color.html("#a6b2c0"), 0.88, 0.02)
		wb.add_child(wvis)
		room.add_child(wb)

	# Industrial wainscoting dado, trim rail, and structural wall pilasters (eliminates bare gray FPV cube)
	var arch_detail := Node3D.new()
	arch_detail.name = "Detail_WorkshopArchitecture"
	arch_detail.add_to_group("quality_detail_prop")
	var dado_specs := [
		[Vector3(0.0, 0.56, -3.59), Vector3(9.6, 1.12, 0.02)],
		[Vector3(0.0, 0.56, 3.59), Vector3(9.6, 1.12, 0.02)],
		[Vector3(-4.79, 0.56, 0.0), Vector3(0.02, 1.12, 7.2)],
		[Vector3(4.79, 0.56, 0.0), Vector3(0.02, 1.12, 7.2)],
	]
	for ds in dado_specs:
		var dado := _make_box_mesh(ds[1], Color.html("#334155"), 0.76, 0.06)
		dado.position = ds[0]
		arch_detail.add_child(dado)
		var trim_sz: Vector3 = ds[1]
		var trim := _make_box_mesh(Vector3(trim_sz.x + 0.01, 0.045, trim_sz.z + 0.01), Color.html("#475569"), 0.52, 0.18)
		trim.position = Vector3((ds[0] as Vector3).x, 1.14, (ds[0] as Vector3).z)
		arch_detail.add_child(trim)
	# Subtle blue-slate safety accent pinstripe at chair-rail height
	var stripe_specs := [
		[Vector3(0.0, 1.175, -3.58), Vector3(9.6, 0.022, 0.015)],
		[Vector3(4.78, 1.175, 0.0), Vector3(0.015, 0.022, 7.2)],
		[Vector3(-4.78, 1.175, 0.0), Vector3(0.015, 0.022, 7.2)],
	]
	for ss in stripe_specs:
		var stp := _make_box_mesh(ss[1], Color.html("#0ea5e9"), 0.42, 0.12)
		stp.position = ss[0]
		arch_detail.add_child(stp)
	# Architectural concrete/steel wall pilasters along east, west, and north walls
	for pz in [-2.2, 0.0, 2.2]:
		for sx in [-4.74, 4.74]:
			var pil := _make_box_mesh(Vector3(0.14, 3.4, 0.18), Color.html("#64748b"), 0.78, 0.10)
			pil.position = Vector3(sx, 1.7, pz)
			arch_detail.add_child(pil)
	for px in [-3.2, -1.6, 1.6, 3.2]:
		var npil := _make_box_mesh(Vector3(0.18, 3.4, 0.14), Color.html("#64748b"), 0.78, 0.10)
		npil.position = Vector3(px, 1.7, -3.54)
		arch_detail.add_child(npil)
	# Pegboard + tool silhouettes above the north workbench
	var pegboard := _make_box_mesh(Vector3(1.96, 0.76, 0.025), Color.html("#2a323e"), 0.72, 0.25)
	pegboard.position = Vector3(0.0, 1.62, -3.56)
	arch_detail.add_child(pegboard)
	var peg_frame := _make_box_mesh(Vector3(2.02, 0.03, 0.035), Color.html("#94a3b8"), 0.42, 0.65)
	peg_frame.position = Vector3(0.0, 2.01, -3.555)
	arch_detail.add_child(peg_frame)
	for ti in range(6):
		var tx := -0.72 + float(ti) * 0.28
		var tool_h := 0.22 + 0.06 * float(ti % 3)
		var tool_bar := _make_box_mesh(Vector3(0.035, tool_h, 0.025), Color.html("#cbd5e1") if (ti % 2 == 0) else Color.html("#e11d48"), 0.42, 0.62)
		tool_bar.position = Vector3(tx, 1.64, -3.535)
		arch_detail.add_child(tool_bar)
	# East wall robotics shelving rack + colorful parts storage bins (visible cleanly in Onboard FPV!)
	var rack_x := 4.46
	for rz in [-0.95, 0.95]:
		for rx_off in [-0.24, 0.24]:
			var post := _make_box_mesh(Vector3(0.04, 2.05, 0.04), Color.html("#262f3b"), 0.48, 0.58)
			post.position = Vector3(rack_x + rx_off, 1.025, rz)
			arch_detail.add_child(post)
	for sy in [0.22, 0.80, 1.38, 1.96]:
		var sh := _make_box_mesh(Vector3(0.52, 0.032, 1.94), Color.html("#475569"), 0.56, 0.42)
		sh.position = Vector3(rack_x, sy, 0.0)
		arch_detail.add_child(sh)
	var bin_cols := [Color.html("#0284c7"), Color.html("#d97706"), Color.html("#dc2626"), Color.html("#059669")]
	for bi in range(4):
		var bz := -0.66 + float(bi) * 0.44
		var b_low := _make_box_mesh(Vector3(0.38, 0.24, 0.32), bin_cols[bi], 0.52, 0.08)
		b_low.position = Vector3(rack_x - 0.02, 0.94, bz)
		arch_detail.add_child(b_low)
		var b_mid := _make_box_mesh(Vector3(0.36, 0.22, 0.30), bin_cols[(bi + 2) % 4], 0.52, 0.08)
		b_mid.position = Vector3(rack_x - 0.02, 1.51, bz)
		arch_detail.add_child(b_mid)
	room.add_child(arch_detail)

	# Ceiling & overhead shop light bars with industrial dark-steel housings
	var ceil_vis := _make_box_mesh(Vector3(10.0, 0.12, 8.0), Color.html("#8b95a3"), 0.9, 0.02)
	ceil_vis.position = Vector3(0.0, 3.46, 0.0)
	room.add_child(ceil_vis)

	for lx in [-0.92, 0.92]:
		var housing := _make_box_mesh(Vector3(1.22, 0.06, 0.32), Color.html("#27303c"), 0.48, 0.55)
		housing.position = Vector3(lx, 3.38, 0.0)
		housing.add_to_group("quality_detail_prop")
		room.add_child(housing)
		var fixture := _make_box_mesh(Vector3(1.14, 0.03, 0.24), Color.html("#f0f7ff"), 0.18, 0.05, Color(0.92, 0.96, 1.0), 1.65)
		fixture.position = Vector3(lx, 3.345, 0.0)
		fixture.add_to_group("quality_detail_prop")
		room.add_child(fixture)

	# Workshop detail props (butcher-block robotics workbench + tool chest along north lab wall)
	var workbench := StaticBody3D.new()
	workbench.name = "Detail_LabWorkbench"
	workbench.collision_layer = LAYER_WORLD
	workbench.collision_mask = 0
	workbench.position = Vector3(0.0, 0.45, -3.15)
	workbench.add_to_group("quality_detail_prop")
	var bcs := CollisionShape3D.new()
	var bbox := BoxShape3D.new()
	bbox.size = Vector3(2.2, 0.9, 0.7)
	bcs.shape = bbox
	workbench.add_child(bcs)

	# Warm oak butcher-block tabletop with subtle wood grain
	var bench_top := _make_box_mesh(Vector3(2.2, 0.055, 0.72), Color.html("#9c744c"), 0.54, 0.05)
	var bt_mat := StandardMaterial3D.new()
	bt_mat.albedo_color = Color.html("#9c744c")
	bt_mat.albedo_texture = _tex_lumber_albedo
	bt_mat.normal_enabled = true
	bt_mat.normal_texture = _tex_lumber_normal
	bt_mat.normal_scale = 0.45
	bt_mat.roughness = 0.54
	bt_mat.metallic = 0.05
	bt_mat.uv1_triplanar = true
	bt_mat.uv1_scale = Vector3(1.5, 1.5, 1.5)
	bt_mat.vertex_color_use_as_albedo = false
	bench_top.material_override = bt_mat
	bench_top.position = Vector3(0.0, 0.422, 0.0)
	workbench.add_child(bench_top)
	# Charcoal tubular steel legs + lower shelf
	for sx in [-1.0, 1.0]:
		for sz in [-1.0, 1.0]:
			var bleg := _make_box_mesh(Vector3(0.055, 0.84, 0.055), Color.html("#272d36"), 0.45, 0.55)
			bleg.position = Vector3(sx * 1.02, -0.02, sz * 0.29)
			workbench.add_child(bleg)
	var lower_shelf := _make_box_mesh(Vector3(2.04, 0.03, 0.58), Color.html("#343c47"), 0.65, 0.35)
	lower_shelf.position = Vector3(0.0, -0.26, 0.0)
	workbench.add_child(lower_shelf)
	# Matte crimson rolling tool chest tucked under right half of bench + silver drawer pulls
	var chest := _make_box_mesh(Vector3(0.76, 0.58, 0.58), Color.html("#991b1b"), 0.42, 0.30)
	chest.position = Vector3(0.58, 0.08, 0.02)
	workbench.add_child(chest)
	for dy in [-0.14, 0.0, 0.14, 0.26]:
		var pull := _make_box_mesh(Vector3(0.56, 0.02, 0.02), Color.html("#cbd5e1"), 0.28, 0.80)
		pull.position = Vector3(0.58, dy, 0.315)
		workbench.add_child(pull)
	room.add_child(workbench)


func _build_table_and_surface(world: RulesetWorld) -> void:
	var board_len_m := BOARD_LENGTH_IN * IN_TO_M
	var board_wid_m := BOARD_WIDTH_IN * IN_TO_M

	_table_body = StaticBody3D.new()
	_table_body.name = "ArenaTable"
	_table_body.collision_layer = LAYER_WORLD
	_table_body.collision_mask = 0
	_table_body.set_meta("arena_kind", "table")

	var table_phys := PhysicsMaterial.new()
	table_phys.friction = 0.85
	table_phys.bounce = 0.0
	_table_body.physics_material_override = table_phys

	# Top board collision box (exact top surface at y = ARENA_SURFACE_Y = 0.85 m)
	var board_cs := CollisionShape3D.new()
	board_cs.name = "BoardCollider"
	var board_box := BoxShape3D.new()
	board_box.size = Vector3(board_len_m, BOARD_THICKNESS_M, board_wid_m)
	board_cs.shape = board_box
	board_cs.position = Vector3(0.0, ARENA_SURFACE_Y - 0.5 * BOARD_THICKNESS_M, 0.0)
	_table_body.add_child(board_cs)

	if physics_only:
		add_child(_table_body)
		return

	var board_vis := asset_library.instantiate_visual(
		"workshop_table_4x8",
		Vector3(board_len_m, BOARD_THICKNESS_M, board_wid_m),
		Color.html("#262b33"),
		"medium",
		"box",
		0.82,
		0.03
	)
	board_vis.position = Vector3(0.0, ARENA_SURFACE_Y - BOARD_THICKNESS_M, 0.0)
	_table_body.add_child(board_vis)

	# Matte painted-plywood track grain skin flush at ARENA_SURFACE_Y (matches GM2 Appendix B/E)
	var ply_skin := MeshInstance3D.new()
	ply_skin.name = "ArenaPlywoodGrainSkin"
	var ply_quad := QuadMesh.new()
	ply_quad.size = Vector2(board_len_m - 0.022, board_wid_m - 0.022)
	ply_skin.mesh = ply_quad
	ply_skin.rotation_degrees = Vector3(-90.0, 0.0, 0.0)
	ply_skin.position = Vector3(0.0, ARENA_SURFACE_Y + 0.00012, 0.0)
	ply_skin.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	var ply_mat := StandardMaterial3D.new()
	ply_mat.albedo_color = Color.WHITE
	ply_mat.albedo_texture = _tex_plywood_albedo
	ply_mat.normal_enabled = true
	ply_mat.normal_texture = _tex_plywood_normal
	ply_mat.normal_scale = 0.55
	ply_mat.roughness = 0.80
	ply_mat.metallic = 0.03
	ply_mat.uv1_scale = Vector3(5.0, 2.5, 1.0)
	ply_mat.vertex_color_use_as_albedo = false
	ply_skin.material_override = ply_mat
	_table_body.add_child(ply_skin)

	# 4 support legs + steel perimeter apron + cross-stretchers + rubber feet + floor contact shadows
	var leg_h := ARENA_SURFACE_Y - BOARD_THICKNESS_M
	var leg_x := 0.5 * board_len_m - 0.12
	var leg_z := 0.5 * board_wid_m - 0.10
	for sx in [-1.0, 1.0]:
		for sz in [-1.0, 1.0]:
			var lcs := CollisionShape3D.new()
			var lbox := BoxShape3D.new()
			lbox.size = Vector3(0.08, leg_h, 0.08)
			lcs.shape = lbox
			lcs.position = Vector3(sx * leg_x, 0.5 * leg_h, sz * leg_z)
			_table_body.add_child(lcs)

			var lvis := _make_box_mesh(Vector3(0.068, leg_h - 0.02, 0.068), Color.html("#2d3540"), 0.44, 0.56)
			lvis.position = Vector3(sx * leg_x, 0.5 * leg_h + 0.01, sz * leg_z)
			_table_body.add_child(lvis)

			var foot := _make_box_mesh(Vector3(0.086, 0.022, 0.086), Color.html("#171b21"), 0.86, 0.08)
			foot.position = Vector3(sx * leg_x, 0.011, sz * leg_z)
			_table_body.add_child(foot)

			var leg_sh := _make_contact_shadow_quad(0.28, 0.28)
			leg_sh.position = Vector3(sx * leg_x, 0.0012, sz * leg_z)
			_table_body.add_child(leg_sh)

	# Tubular steel apron rails under table top + lower structural cross-stretchers
	var apron_y := ARENA_SURFACE_Y - BOARD_THICKNESS_M - 0.032
	for sz in [-1.0, 1.0]:
		var rail_x := _make_box_mesh(Vector3(2.0 * leg_x, 0.056, 0.044), Color.html("#252c36"), 0.46, 0.58)
		rail_x.position = Vector3(0.0, apron_y, sz * leg_z)
		_table_body.add_child(rail_x)
	for sx in [-1.0, 1.0]:
		var rail_z := _make_box_mesh(Vector3(0.044, 0.056, 2.0 * leg_z), Color.html("#252c36"), 0.46, 0.58)
		rail_z.position = Vector3(sx * leg_x, apron_y, 0.0)
		_table_body.add_child(rail_z)
		var brace_z := _make_box_mesh(Vector3(0.040, 0.040, 2.0 * leg_z - 0.06), Color.html("#333d4a"), 0.48, 0.52)
		brace_z.position = Vector3(sx * leg_x, 0.24, 0.0)
		brace_z.add_to_group("quality_detail_prop")
		_table_body.add_child(brace_z)
	var center_tie := _make_box_mesh(Vector3(2.0 * leg_x - 0.06, 0.040, 0.044), Color.html("#333d4a"), 0.48, 0.52)
	center_tie.position = Vector3(0.0, 0.24, 0.0)
	center_tie.add_to_group("quality_detail_prop")
	_table_body.add_child(center_tie)

	add_child(_table_body)

	# Painted arena surface markings (track ring, checkered line, start box)
	var markings := Node3D.new()
	markings.name = "ArenaMarkings"
	add_child(markings)

	_build_white_track_ring(markings)
	if world != null:
		_build_track_direction_chevrons(markings, world)
		_build_checker_band(markings, world.checker_band_in)
		_build_zone_outline(markings, "StartBox", world.start_box_in, Color.html("#16a34a"), "START", true)


func _build_white_track_ring(parent: Node3D) -> void:
	var outer := PackedVector2Array()
	for pt in SensorSuite.DEFAULT_OUTER_RING:
		outer.append(Vector2(float(pt[0]), float(pt[1])))
	var inner := PackedVector2Array()
	for pt in SensorSuite.DEFAULT_INNER_RING:
		inner.append(Vector2(float(pt[0]), float(pt[1])))

	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	var y_top := ARENA_SURFACE_Y + 0.0005
	var n := outer.size()
	for i in range(n):
		var j := (i + 1) % n
		var o0 := arena_in_to_world(outer[i].x, outer[i].y, 0.0, y_top)
		var o1 := arena_in_to_world(outer[j].x, outer[j].y, 0.0, y_top)
		var i0 := arena_in_to_world(inner[i].x, inner[i].y, 0.0, y_top)
		var i1 := arena_in_to_world(inner[j].x, inner[j].y, 0.0, y_top)

		st.set_normal(Vector3.UP)
		st.add_vertex(o0)
		st.set_normal(Vector3.UP)
		st.add_vertex(i0)
		st.set_normal(Vector3.UP)
		st.add_vertex(i1)

		st.set_normal(Vector3.UP)
		st.add_vertex(o0)
		st.set_normal(Vector3.UP)
		st.add_vertex(i1)
		st.set_normal(Vector3.UP)
		st.add_vertex(o1)

	var mi := MeshInstance3D.new()
	mi.name = "TrackWhiteRing"
	mi.mesh = st.commit()
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color.html("#f0f3f7")
	mat.roughness = 0.72
	mat.vertex_color_use_as_albedo = false
	mi.material_override = mat
	parent.add_child(mi)


func _build_track_direction_chevrons(parent: Node3D, world: RulesetWorld) -> void:
	# Subtle painted direction chevrons on dark track asphalt between the white oval and
	# center divider so CCW vs CW ruleset worlds are immediately distinguishable in 3D.
	var dir_str := world.direction if world != null else "ccw"
	var low_sign := -1.0 if dir_str == "cw" else 1.0
	var high_sign := -low_sign
	var specs: Array = [
		[56.0, 17.8, low_sign],
		[68.0, 17.8, low_sign],
		[56.0, 30.2, high_sign],
		[68.0, 30.2, high_sign],
	]
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)
	var y_top := ARENA_SURFACE_Y + 0.0006
	var half_len := 1.45
	var half_w := 1.40
	var stroke := 0.52
	for sp in specs:
		var cx := float(sp[0])
		var cy := float(sp[1])
		var sgn := float(sp[2])
		var tip_f := Vector2(cx + sgn * half_len, cy)
		var tip_b := Vector2(cx + sgn * (half_len - stroke), cy)
		var top_f := Vector2(cx - sgn * (half_len - stroke), cy + half_w)
		var top_b := Vector2(cx - sgn * half_len, cy + half_w)
		var bot_f := Vector2(cx - sgn * (half_len - stroke), cy - half_w)
		var bot_b := Vector2(cx - sgn * half_len, cy - half_w)
		for quad in [[tip_f, tip_b, top_b, top_f], [tip_f, bot_f, bot_b, tip_b]]:
			var q0 := arena_in_to_world((quad[0] as Vector2).x, (quad[0] as Vector2).y, 0.0, y_top)
			var q1 := arena_in_to_world((quad[1] as Vector2).x, (quad[1] as Vector2).y, 0.0, y_top)
			var q2 := arena_in_to_world((quad[2] as Vector2).x, (quad[2] as Vector2).y, 0.0, y_top)
			var q3 := arena_in_to_world((quad[3] as Vector2).x, (quad[3] as Vector2).y, 0.0, y_top)
			_add_world_quad_up(st, q0, q1, q2, q3)

	var mi := MeshInstance3D.new()
	mi.name = "TrackDirectionChevrons"
	mi.mesh = st.commit()
	mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	mi.set_meta("track_direction", dir_str)
	var mat := StandardMaterial3D.new()
	mat.albedo_color = Color.html("#7b8ea6")
	mat.roughness = 0.78
	mat.cull_mode = BaseMaterial3D.CULL_DISABLED
	mi.material_override = mat
	parent.add_child(mi)


func _build_checker_band(parent: Node3D, cb: Dictionary) -> void:
	if cb.is_empty():
		return
	var x0 := float(cb.get("x0", 25.0))
	var x1 := float(cb.get("x1", 29.0))
	var sq: Vector2 = cb.get("square_in", Vector2(1.333, 1.5))
	var dx := maxf(0.1, sq.x)
	var dy := maxf(0.1, sq.y)
	var cols := maxi(1, int(roundf((x1 - x0) / dx)))
	var step_x := (x1 - x0) / float(cols)

	var st_white := SurfaceTool.new()
	st_white.begin(Mesh.PRIMITIVE_TRIANGLES)
	var st_black := SurfaceTool.new()
	st_black.begin(Mesh.PRIMITIVE_TRIANGLES)

	var y_top := ARENA_SURFACE_Y + 0.0007
	for band_key in ["low_y", "high_y"]:
		var yr: Vector2 = cb.get(band_key, Vector2(1.0, 16.0))
		var rows := maxi(1, int(roundf((yr.y - yr.x) / dy)))
		var step_y := (yr.y - yr.x) / float(rows)
		for ix in range(cols):
			for iy in range(rows):
				var sx0 := x0 + float(ix) * step_x
				var sx1 := sx0 + step_x
				var sy0 := yr.x + float(iy) * step_y
				var sy1 := sy0 + step_y
				var is_white := ((ix + iy) % 2) == 0
				var st := st_white if is_white else st_black
				_add_world_quad_up(
					st,
					arena_in_to_world(sx0, sy0, 0.0, y_top),
					arena_in_to_world(sx1, sy0, 0.0, y_top),
					arena_in_to_world(sx1, sy1, 0.0, y_top),
					arena_in_to_world(sx0, sy1, 0.0, y_top)
				)

	var mesh := st_white.commit()
	var mat_w := StandardMaterial3D.new()
	mat_w.albedo_color = Color.html("#f4f6f8")
	mat_w.roughness = 0.72
	mat_w.vertex_color_use_as_albedo = false
	mesh.surface_set_material(0, mat_w)

	var black_mesh := st_black.commit()
	if black_mesh.get_surface_count() > 0:
		var arrays := black_mesh.surface_get_arrays(0)
		mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arrays)
		var mat_b := StandardMaterial3D.new()
		mat_b.albedo_color = Color.html("#15181c")
		mat_b.roughness = 0.78
		mat_b.vertex_color_use_as_albedo = false
		mesh.surface_set_material(1, mat_b)

	var mi := MeshInstance3D.new()
	mi.name = "CheckerStartFinishBand"
	mi.mesh = mesh
	parent.add_child(mi)


func _add_world_quad_up(st: SurfaceTool, p00: Vector3, p10: Vector3, p11: Vector3, p01: Vector3) -> void:
	# Winding order CCW looking from +Y (p00 -> p01 -> p11, p00 -> p11 -> p10)
	st.set_normal(Vector3.UP)
	st.add_vertex(p00)
	st.set_normal(Vector3.UP)
	st.add_vertex(p01)
	st.set_normal(Vector3.UP)
	st.add_vertex(p11)

	st.set_normal(Vector3.UP)
	st.add_vertex(p00)
	st.set_normal(Vector3.UP)
	st.add_vertex(p11)
	st.set_normal(Vector3.UP)
	st.add_vertex(p10)


func _build_zone_outline(
	parent: Node3D,
	node_name: String,
	rect_dict: Dictionary,
	color: Color,
	label_text: String,
	white_fill: bool = false,
	glow_energy: float = 0.0,
	strip_width_m: float = 0.012
) -> Node3D:
	var x0 := float(rect_dict.get("x0", 0.0))
	var y0 := float(rect_dict.get("y0", 0.0))
	var x1 := float(rect_dict.get("x1", 0.0))
	var y1 := float(rect_dict.get("y1", 0.0))
	var cx := 0.5 * (x0 + x1)
	var cy := 0.5 * (y0 + y1)
	var w_m := (x1 - x0) * IN_TO_M
	var d_m := (y1 - y0) * IN_TO_M
	var strip := maxf(0.004, strip_width_m)

	var root_n := Node3D.new()
	root_n.name = node_name
	root_n.position = arena_in_to_world(cx, cy, 0.0)

	if white_fill:
		var pad := _make_box_mesh(Vector3(w_m, 0.0005, d_m), COL_PAINTED_WHITE, 0.82, 0.0)
		pad.position = Vector3(0.0, 0.0003, 0.0)
		root_n.add_child(pad)
	else:
		var pad := _make_box_mesh(Vector3(w_m, 0.001, d_m), Color(color.r, color.g, color.b, 0.16), 0.8, 0.0)
		pad.position = Vector3(0.0, 0.0006, 0.0)
		var pad_mat := pad.material_override as StandardMaterial3D
		if pad_mat != null:
			pad_mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		root_n.add_child(pad)

	var edges := [
		[Vector3(0.0, 0.0009, -0.5 * d_m), Vector3(w_m, 0.0011, strip)],
		[Vector3(0.0, 0.0009, 0.5 * d_m), Vector3(w_m, 0.0011, strip)],
		[Vector3(-0.5 * w_m, 0.0009, 0.0), Vector3(strip, 0.0011, d_m)],
		[Vector3(0.5 * w_m, 0.0009, 0.0), Vector3(strip, 0.0011, d_m)],
	]
	var edge_rough := 0.38 if glow_energy > 0.0 else 0.65
	var edge_emit := color if glow_energy > 0.0 else Color.BLACK
	for e in edges:
		var bar := _make_box_mesh(e[1], color, edge_rough, 0.0, edge_emit, glow_energy)
		bar.position = e[0]
		root_n.add_child(bar)

	if not label_text.is_empty():
		var lbl := Label3D.new()
		lbl.name = "ZoneLabel"
		lbl.text = label_text
		lbl.font_size = 64
		lbl.outline_size = 8
		lbl.outline_modulate = Color(0.95, 0.97, 1.0, 0.90) if white_fill else Color(0.04, 0.06, 0.09, 0.88)
		lbl.pixel_size = 0.00072 if (glow_energy > 0.0 and label_text.length() > 6) else 0.00084
		lbl.modulate = (color if white_fill and color.b > color.r + 0.2 else Color.html("#1e293b")) if white_fill else color
		lbl.rotation_degrees = Vector3(-90.0, 0.0, 0.0)
		var lbl_z := ((-0.27 * d_m) if glow_energy > 0.0 else (-0.32 * d_m)) if (white_fill and node_name.begins_with("PitBox_")) else 0.0
		lbl.position = Vector3(0.0, 0.0024, lbl_z)
		root_n.add_child(lbl)

	parent.add_child(root_n)
	return root_n


func _build_barriers(world: RulesetWorld) -> void:
	var barriers_root := Node3D.new()
	barriers_root.name = "ArenaBarriers"
	add_child(barriers_root)

	for b in world.get_physical_barriers_in():
		var bid := str(b.get("id", "barrier"))
		var kind := str(b.get("kind", "wall"))
		var x0 := float(b["x0"])
		var y0 := float(b["y0"])
		var x1 := float(b["x1"])
		var y1 := float(b["y1"])
		var h_in := float(b.get("height_in", 4.0))
		var dyaw := float(b.get("dyaw_rad", 0.0))

		var cx_in := 0.5 * (x0 + x1)
		var cy_in := 0.5 * (y0 + y1)
		var size_m := Vector3((x1 - x0) * IN_TO_M, h_in * IN_TO_M, (y1 - y0) * IN_TO_M)

		var body := StaticBody3D.new()
		body.name = "Barrier_%s" % bid
		body.collision_layer = LAYER_BARRIER
		body.collision_mask = 0
		body.position = arena_in_to_world(cx_in, cy_in, 0.5 * h_in)
		if absf(dyaw) > 1e-8:
			body.rotation = Vector3(0.0, dyaw, 0.0)
		body.set_meta("arena_kind", kind)
		body.set_meta("barrier_id", bid)
		body.add_to_group("arena_barrier")

		var pmat := PhysicsMaterial.new()
		pmat.friction = 0.45
		pmat.bounce = 0.05
		body.physics_material_override = pmat

		var cs := CollisionShape3D.new()
		var box := BoxShape3D.new()
		box.size = size_m
		cs.shape = box
		body.add_child(cs)

		# GM2 Appendix B / field drawing: racecourse walls + dividers painted gray (Winter Chill),
		# pit area perimeter walls (x <= 28 in) painted black (Onyx). Single collider preserved.
		if kind == "wall" and x0 < PIT_RACE_SPLIT_X_IN and x1 > PIT_RACE_SPLIT_X_IN:
			body.set_meta("wall_color", "split")
			if not physics_only:
				var pit_len_in := PIT_RACE_SPLIT_X_IN - x0
				var race_len_in := x1 - PIT_RACE_SPLIT_X_IN
				var pit_size_m := Vector3(pit_len_in * IN_TO_M, size_m.y, size_m.z)
				var race_size_m := Vector3(race_len_in * IN_TO_M, size_m.y, size_m.z)
				var pit_cx_off := ((x0 + 0.5 * pit_len_in) - cx_in) * IN_TO_M
				var race_cx_off := ((PIT_RACE_SPLIT_X_IN + 0.5 * race_len_in) - cx_in) * IN_TO_M

				var vis_pit := asset_library.instantiate_visual("barrier_wall", pit_size_m, COL_BLACK_WALL, "medium", "box", 0.82, 0.02)
				_apply_lumber_texture_to_subtree(vis_pit, COL_BLACK_WALL, 0.82)
				vis_pit.position = Vector3(pit_cx_off, -0.5 * size_m.y, 0.0)
				body.add_child(vis_pit)

				var vis_race := asset_library.instantiate_visual("barrier_wall", race_size_m, COL_GRAY_WALL, "medium", "box", 0.78, 0.02)
				_apply_lumber_texture_to_subtree(vis_race, COL_GRAY_WALL, 0.78)
				vis_race.position = Vector3(race_cx_off, -0.5 * size_m.y, 0.0)
				body.add_child(vis_race)
		else:
			var is_pit_wall := (kind == "wall" and x1 <= PIT_RACE_SPLIT_X_IN + 0.5)
			body.set_meta("wall_color", "black" if is_pit_wall else "gray")
			if not physics_only:
				var col := COL_BLACK_WALL if is_pit_wall else COL_GRAY_WALL
				var rough := 0.82 if is_pit_wall else 0.78
				var vis := asset_library.instantiate_visual("barrier_%s" % kind, size_m, col, "medium", "box", rough, 0.02)
				_apply_lumber_texture_to_subtree(vis, col, rough)
				vis.position = Vector3(0.0, -0.5 * size_m.y, 0.0)
				body.add_child(vis)

		barriers_root.add_child(body)
		_barrier_bodies.append(body)


func _build_pit_boxes_and_rails(world: RulesetWorld, layout: ArenaLayoutModel) -> void:
	var pit_root := Node3D.new()
	pit_root.name = "PitBoxesAndRails"
	add_child(pit_root)

	_assigned_pit_box = world.assigned_box
	for b in world.pit_boxes_in:
		var box_num := int(b.get("box", 0))
		if not physics_only:
			var is_assigned := (box_num == world.assigned_box)
			var col := Color.html("#0ea5e9") if is_assigned else Color.html("#94a3b8")
			var box_lbl := "TARGET #%d" % box_num if is_assigned else "BOX %d" % box_num
			var marker := _build_zone_outline(
				pit_root,
				"PitBox_%d" % box_num,
				b,
				col,
				box_lbl,
				true,
				0.75 if is_assigned else 0.0,
				0.018 if is_assigned else 0.012
			)
			marker.set_meta("assigned_target", is_assigned)
			if is_assigned:
				# Dedicated uncached material for dynamic cyan (TARGET) -> emerald (PARKED >75%) glow
				var border_dyn := StandardMaterial3D.new()
				border_dyn.albedo_color = col
				border_dyn.roughness = 0.38
				border_dyn.metallic = 0.0
				border_dyn.vertex_color_use_as_albedo = false
				border_dyn.emission_enabled = true
				border_dyn.emission = col
				border_dyn.emission_energy_multiplier = 0.75
				_active_pit_border_mats.append(border_dyn)
				for ch in marker.get_children():
					if ch is MeshInstance3D:
						var mi := ch as MeshInstance3D
						var em := mi.material_override as StandardMaterial3D
						if em != null and em.emission_enabled:
							mi.material_override = border_dyn
					elif ch is Label3D and ch.name == "ZoneLabel":
						_active_pit_label = ch as Label3D

				# Visual-only glowing inner corner accents on assigned Pit Box floor pad
				var w_m := (float(b["x1"]) - float(b["x0"])) * IN_TO_M
				var d_m := (float(b["y1"]) - float(b["y0"])) * IN_TO_M
				var accent_dyn := StandardMaterial3D.new()
				accent_dyn.albedo_color = Color.html("#38bdf8")
				accent_dyn.roughness = 0.30
				accent_dyn.metallic = 0.0
				accent_dyn.vertex_color_use_as_albedo = false
				accent_dyn.emission_enabled = true
				accent_dyn.emission = Color.html("#38bdf8")
				accent_dyn.emission_energy_multiplier = 0.95
				_active_pit_accent_mats.append(accent_dyn)
				var halo := _make_box_mesh(
					Vector3(w_m - 0.028, 0.0008, 0.008),
					Color.html("#38bdf8"),
					0.30,
					0.0,
					Color.html("#38bdf8"),
					0.95
				)
				halo.name = "ActivePitAccentBar"
				halo.material_override = accent_dyn
				halo.position = Vector3(0.0, 0.0012, -0.5 * d_m + 0.016)
				marker.add_child(halo)
			_pit_box_markers[box_num] = marker

		# Proposed pit-box rails positioned at nominal blue tire target inside each box
		# (omitted when pit_fixture_enabled == false for 0 mm organizer bare-floor mode)
		if world == null or world.pit_fixture_enabled:
			var box_cy := 0.5 * (float(b["y0"]) + float(b["y1"]))
			var rail_center_in := Vector2(float(b["x0"]) + 4.5, box_cy - 2.0)
			_spawn_pit_rail_pair(pit_root, "PitRails_Box%d" % box_num, rail_center_in, 0.0, box_num)

	if layout != null:
		for pr in layout.get_pit_rails():
			var item_id := str(pr.get("id", "pit_rail"))
			var cx_in := float(pr.get("cx_in", 6.0))
			var cy_in := float(pr.get("cy_in", 9.0))
			var yaw_rad := float(pr.get("yaw_rad", 0.0))
			var len_m := float(pr.get("length_in", 4.5)) * IN_TO_M
			var wid_m := float(pr.get("width_in", 1.0)) * IN_TO_M
			var hgt_m := float(pr.get("height_in", 1.5)) * IN_TO_M
			_spawn_single_custom_rail(pit_root, "CustomRail_%s" % item_id, Vector2(cx_in, cy_in), yaw_rad, Vector3(len_m, hgt_m, wid_m))


func _spawn_pit_rail_pair(parent: Node3D, node_name: String, center_in: Vector2, yaw_rad: float, box_num: int) -> void:
	var body := StaticBody3D.new()
	body.name = node_name
	body.collision_layer = LAYER_BARRIER
	body.collision_mask = 0
	body.position = arena_in_to_world(center_in.x, center_in.y, 0.0)
	body.rotation = Vector3(0.0, yaw_rad, 0.0)
	body.set_meta("arena_kind", "pit_rail")
	body.set_meta("pit_box", box_num)
	body.add_to_group("pit_rail")

	var pmat := PhysicsMaterial.new()
	pmat.friction = 0.55
	body.physics_material_override = pmat

	var rail_size := Vector3(RAIL_LENGTH_M, RAIL_HEIGHT_M, RAIL_WIDTH_M)
	for side in [-1.0, 1.0]:
		var cs := CollisionShape3D.new()
		var box := BoxShape3D.new()
		box.size = rail_size
		cs.shape = box
		cs.position = Vector3(0.0, 0.5 * RAIL_HEIGHT_M, side * RAIL_HALF_SPAN_M)
		body.add_child(cs)

		if not physics_only:
			var vis := asset_library.instantiate_visual("pit_rail_fixture", rail_size, Color.html("#7c8999"), "medium", "box", 0.48, 0.35)
			vis.position = Vector3(0.0, 0.0, side * RAIL_HALF_SPAN_M)
			body.add_child(vis)

	parent.add_child(body)
	_pit_rail_bodies.append(body)


func _spawn_single_custom_rail(parent: Node3D, node_name: String, center_in: Vector2, yaw_rad: float, size_m: Vector3) -> void:
	var body := StaticBody3D.new()
	body.name = node_name
	body.collision_layer = LAYER_BARRIER
	body.collision_mask = 0
	body.position = arena_in_to_world(center_in.x, center_in.y, 0.5 * size_m.y * M_TO_IN)
	body.rotation = Vector3(0.0, yaw_rad, 0.0)
	body.set_meta("arena_kind", "pit_rail")
	body.add_to_group("pit_rail")

	var cs := CollisionShape3D.new()
	var box := BoxShape3D.new()
	box.size = size_m
	cs.shape = box
	body.add_child(cs)

	if not physics_only:
		var vis := asset_library.instantiate_visual("pit_rail_fixture", size_m, Color.html("#7c8999"), "medium", "box", 0.48, 0.35)
		vis.position = Vector3(0.0, -0.5 * size_m.y, 0.0)
		body.add_child(vis)

	parent.add_child(body)
	_pit_rail_bodies.append(body)


func _build_tags_and_flag(world: RulesetWorld, layout: ArenaLayoutModel) -> void:
	var custom_tags := layout.get_items_by_kind(["tag_post"]) if layout != null else []
	var custom_flags := layout.get_items_by_kind(["flag_post"]) if layout != null else []
	if physics_only and custom_tags.is_empty() and custom_flags.is_empty():
		return

	var fixtures := Node3D.new()
	fixtures.name = "TagAndFlagPosts"
	add_child(fixtures)

	var assigned_box := world.assigned_box if world != null else 1
	var default_tag := world.get_physical_tag_pose_in() if world != null else Vector2(28.0, 39.0)
	var default_flag := world.get_physical_flag_pose_in() if world != null else Vector2(30.0, 39.0)
	var tag_dyaw := 0.0
	var flag_dyaw := 0.0
	if world != null and world.g02_tolerance_in > 0.0:
		var tp: Dictionary = world.physical_perturbations.get("tag_post", {})
		var fp: Dictionary = world.physical_perturbations.get("flag_post", {})
		tag_dyaw = float(tp.get("dyaw_rad", 0.0))
		flag_dyaw = float(fp.get("dyaw_rad", 0.0))

	if custom_tags.is_empty():
		if not physics_only:
			_tag_post_nodes.append(_build_tag_post(fixtures, "AprilTagPost_Default", default_tag, tag_dyaw, assigned_box, true))
	else:
		for ct in custom_tags:
			var pos := Vector2(float(ct["cx_in"]), float(ct["cy_in"]))
			_tag_post_nodes.append(_build_tag_post(fixtures, "AprilTagPost_%s" % str(ct["id"]), pos, float(ct["yaw_rad"]), assigned_box, false))

	var flag_pos := default_flag
	var flag_yaw := flag_dyaw
	var overhead := true
	if not custom_flags.is_empty():
		var cf: Dictionary = custom_flags[custom_flags.size() - 1]
		flag_pos = Vector2(float(cf["cx_in"]), float(cf["cy_in"]))
		flag_yaw = float(cf["yaw_rad"])
		overhead = false
	if not physics_only or not overhead:
		_flag_post_node = _build_flag_post(fixtures, "StartFlagPost", flag_pos, flag_yaw, overhead)

	# Visual-only 68 mm AprilTag 41h12 plaques mounted on the west pit wall behind Boxes 1-3 (GM2 / Build Guide p. 12)
	if not physics_only and world != null:
		var west_inner_x := world.walls_inner_in.position.x + 0.05
		for b in world.pit_boxes_in:
			var box_num := int(b.get("box", 0))
			if box_num < 1 or box_num > 3:
				continue
			var box_cy := 0.5 * (float(b["y0"]) + float(b["y1"]))
			_build_wall_apriltag_plaque(
				fixtures,
				"PitWallAprilTag_%d" % box_num,
				Vector2(west_inner_x, box_cy),
				box_num,
				box_num == assigned_box
			)


func _build_wall_apriltag_plaque(
	parent: Node3D,
	node_name: String,
	pos_in: Vector2,
	tag_id: int,
	is_assigned: bool = false
) -> void:
	var root_n := Node3D.new()
	root_n.name = node_name
	root_n.position = arena_in_to_world(pos_in.x, pos_in.y, 2.0)
	root_n.set_meta("assigned_target", is_assigned)

	if is_assigned:
		var bezel_dyn := StandardMaterial3D.new()
		bezel_dyn.albedo_color = Color.html("#0ea5e9")
		bezel_dyn.roughness = 0.30
		bezel_dyn.metallic = 0.05
		bezel_dyn.vertex_color_use_as_albedo = false
		bezel_dyn.emission_enabled = true
		bezel_dyn.emission = Color.html("#38bdf8")
		bezel_dyn.emission_energy_multiplier = 1.10
		_active_pit_accent_mats.append(bezel_dyn)
		var bezel := _make_box_mesh(
			Vector3(0.002, 0.082, 0.082),
			Color.html("#0ea5e9"),
			0.30,
			0.05,
			Color.html("#38bdf8"),
			1.10
		)
		bezel.name = "ActiveTagBezel"
		bezel.material_override = bezel_dyn
		bezel.position = Vector3(-0.0014, 0.0, 0.0)
		root_n.add_child(bezel)

	var plaque := MeshInstance3D.new()
	var qm := QuadMesh.new()
	qm.size = Vector2(0.068, 0.068) # 68 mm square tagStandard41h12 (GM2 Appendix C)
	plaque.mesh = qm
	plaque.rotation_degrees = Vector3(0.0, 90.0, 0.0) # Face +X toward pit boxes

	var mat := StandardMaterial3D.new()
	mat.roughness = 0.45
	mat.metallic = 0.0
	mat.vertex_color_use_as_albedo = false
	var tex_path := "res://assets/textures/apriltag_41h12_id%d.png" % clampi(tag_id, 1, 3)
	if ResourceLoader.exists(tex_path):
		var tex := ResourceLoader.load(tex_path)
		if tex is Texture2D:
			mat.albedo_texture = tex as Texture2D
			mat.texture_filter = BaseMaterial3D.TEXTURE_FILTER_NEAREST_WITH_MIPMAPS
	else:
		mat.albedo_color = Color.html("#f5f5f5")
	plaque.material_override = mat
	root_n.add_child(plaque)
	parent.add_child(root_n)


func _build_tag_post(
	parent: Node3D,
	node_name: String,
	pos_in: Vector2,
	yaw_rad: float,
	box_id: int,
	overhead_cantilever: bool
) -> Node3D:
	var post_root := Node3D.new()
	post_root.name = node_name
	post_root.position = arena_in_to_world(pos_in.x, pos_in.y, 0.0)
	post_root.rotation = Vector3(0.0, yaw_rad, 0.0)
	post_root.set_meta("arena_kind", "tag_post")

	var board_y := 0.23 if overhead_cantilever else 0.14
	var board_sz := Vector3(0.012, 0.075, 0.075)
	var board_vis := asset_library.instantiate_visual("apriltag_flag_post", board_sz, Color.html("#f5f5f5"), "medium", "box", 0.55, 0.05)
	board_vis.position = Vector3(0.0, board_y - 0.5 * board_sz.y, 0.0)
	post_root.add_child(board_vis)

	var lbl := Label3D.new()
	lbl.name = "TagIdLabel"
	lbl.text = "TAG\n#%d" % box_id
	lbl.font_size = 32
	lbl.pixel_size = 0.0016
	lbl.modulate = Color.html("#111111")
	lbl.rotation_degrees = Vector3(0.0, -90.0, 0.0)
	lbl.position = Vector3(-0.008, board_y, 0.0)
	post_root.add_child(lbl)

	if overhead_cantilever:
		# Overhead gantry bar anchored at north outer wall (y=47.2 in) so drive lane stays unobstructed
		var north_wall_z := -(47.2 - pos_in.y) * IN_TO_M
		var arm_len := absf(north_wall_z)
		var arm := _make_box_mesh(Vector3(0.014, 0.014, arm_len), Color.html("#4a5568"), 0.5, 0.4)
		arm.position = Vector3(0.0, board_y + 0.05, north_wall_z * 0.5)
		post_root.add_child(arm)

		var upright := _make_box_mesh(Vector3(0.02, board_y + 0.05, 0.02), Color.html("#4a5568"), 0.5, 0.4)
		upright.position = Vector3(0.0, (board_y + 0.05) * 0.5, north_wall_z)
		post_root.add_child(upright)
	else:
		var body := StaticBody3D.new()
		body.collision_layer = LAYER_BARRIER
		body.collision_mask = 0
		body.set_meta("arena_kind", "post")
		var cs := CollisionShape3D.new()
		var box := BoxShape3D.new()
		box.size = Vector3(0.04, 0.20, 0.04)
		cs.shape = box
		cs.position = Vector3(0.0, 0.10, 0.0)
		body.add_child(cs)
		body.add_child(_make_box_mesh(Vector3(0.028, 0.20, 0.028), Color.html("#4a5568"), 0.5, 0.4))
		post_root.add_child(body)

	parent.add_child(post_root)
	return post_root


func _build_flag_post(
	parent: Node3D,
	node_name: String,
	pos_in: Vector2,
	yaw_rad: float,
	overhead_cantilever: bool
) -> Node3D:
	var post_root := Node3D.new()
	post_root.name = node_name
	post_root.position = arena_in_to_world(pos_in.x, pos_in.y, 0.0)
	post_root.rotation = Vector3(0.0, yaw_rad, 0.0)
	post_root.set_meta("arena_kind", "flag_post")

	var top_y := 0.28
	if overhead_cantilever:
		var north_wall_z := -(47.2 - pos_in.y) * IN_TO_M
		var arm_len := absf(north_wall_z)
		var arm := _make_box_mesh(Vector3(0.012, 0.012, arm_len), Color.html("#4a5568"), 0.5, 0.4)
		arm.position = Vector3(0.0, top_y, north_wall_z * 0.5)
		post_root.add_child(arm)
		var upright := _make_box_mesh(Vector3(0.02, top_y, 0.02), Color.html("#4a5568"), 0.5, 0.4)
		upright.position = Vector3(0.0, top_y * 0.5, north_wall_z)
		post_root.add_child(upright)
	else:
		var body := StaticBody3D.new()
		body.collision_layer = LAYER_BARRIER
		body.collision_mask = 0
		body.set_meta("arena_kind", "post")
		var cs := CollisionShape3D.new()
		var box := BoxShape3D.new()
		box.size = Vector3(0.036, top_y, 0.036)
		cs.shape = box
		cs.position = Vector3(0.0, top_y * 0.5, 0.0)
		body.add_child(cs)
		var mast := _make_box_mesh(Vector3(0.024, top_y, 0.024), Color.html("#4a5568"), 0.5, 0.4)
		mast.position = Vector3(0.0, top_y * 0.5, 0.0)
		body.add_child(mast)
		post_root.add_child(body)

	_flag_arm_node = Node3D.new()
	_flag_arm_node.name = "FlagArmPivot"
	_flag_arm_node.position = Vector3(0.0, top_y - 0.01, 0.0)
	var rod := _make_box_mesh(Vector3(0.095, 0.006, 0.006), Color.html("#d1d5db"), 0.4, 0.4)
	rod.position = Vector3(0.047, 0.0, 0.0)
	_flag_arm_node.add_child(rod)

	var pennant := _make_box_mesh(Vector3(0.055, 0.040, 0.004), Color.html("#2ecc71"), 0.55, 0.05)
	pennant.position = Vector3(0.068, -0.020, 0.0)
	_flag_arm_node.add_child(pennant)

	post_root.add_child(_flag_arm_node)
	parent.add_child(post_root)
	return post_root


func _build_plush_obstacles(layout: ArenaLayoutModel, movable: bool) -> void:
	var plush_root := Node3D.new()
	plush_root.name = "PlushObstacles"
	add_child(plush_root)

	var plush_idx := 0
	for obs in layout.get_plush_obstacles():
		var item_id := str(obs.get("id", "plush"))
		var kind := str(obs.get("kind", "plush_guide"))
		var cx_in := float(obs.get("cx_in", 52.0))
		var cy_in := float(obs.get("cy_in", 12.0))
		var yaw_rad := float(obs.get("yaw_rad", 0.0))
		var def_l := 5.0 if kind == "plush_single" else (8.0 if kind == "plush_small" else 8.55)
		var def_w := 4.2 if kind == "plush_single" else (4.0 if kind == "plush_small" else 8.2)
		var def_h := 4.0 if (kind == "plush_single" or kind == "plush_small") else 5.5
		var len_in := float(obs.get("length_in", def_l))
		var wid_in := float(obs.get("width_in", def_w))
		var hgt_in := float(obs.get("height_in", def_h))

		var size_m := Vector3(len_in * IN_TO_M, hgt_in * IN_TO_M, wid_in * IN_TO_M)
		var body := RigidBody3D.new()
		body.name = "Plush_%s" % item_id
		body.mass = PLUSH_MASS_KG
		body.collision_layer = LAYER_PLUSH
		body.collision_mask = LAYER_WORLD | LAYER_BARRIER | LAYER_ROBOT | LAYER_MECHANISM | LAYER_PLUSH | LAYER_TIRE
		body.linear_damp = 2.0
		body.angular_damp = 2.0
		body.can_sleep = false
		body.contact_monitor = true
		body.max_contacts_reported = 8
		body.freeze_mode = RigidBody3D.FREEZE_MODE_STATIC
		body.freeze = not movable
		body.position = arena_in_to_world(cx_in, cy_in, 0.5 * hgt_in)
		body.rotation = Vector3(0.0, yaw_rad, 0.0)
		body.set_meta("arena_kind", "plush")
		body.set_meta("item_id", item_id)
		body.set_meta("plush_kind", kind)
		body.set_meta("length_in", len_in)
		body.set_meta("width_in", wid_in)
		body.set_meta("height_in", hgt_in)
		body.set_meta("experimental_placeholder", bool(obs.get("experimental_placeholder", false)))
		body.add_to_group("plush_obstacle")

		var pmat := PhysicsMaterial.new()
		pmat.friction = 0.55
		pmat.bounce = 0.08
		body.physics_material_override = pmat

		var cs := CollisionShape3D.new()
		var box := BoxShape3D.new()
		box.size = size_m
		cs.shape = box
		body.add_child(cs)

		if not physics_only:
			var use_small_asset := (
				kind == "plush_small"
				or (kind == "plush_single" and _current_world != null and _current_world.world_id == "world-ccw-line-sq-adv-small")
			)
			var asset_id := "plush_vehicle_small" if use_small_asset else "plush_vehicle_guide"
			var col: Color = PLUSH_PALETTE[plush_idx % PLUSH_PALETTE.size()]
			plush_idx += 1
			var vis := asset_library.instantiate_visual(asset_id, size_m, col, "medium", "box", 0.88, 0.0)
			vis.position = Vector3(0.0, -0.5 * size_m.y, 0.0)
			body.add_child(vis)

			var plush_sh := _make_contact_shadow_quad(size_m.x * 1.18, size_m.z * 1.18)
			plush_sh.position = Vector3(0.0, -0.5 * size_m.y + 0.0010, 0.0)
			body.add_child(plush_sh)

		plush_root.add_child(body)
		_plush_bodies.append(body)


func _build_human_discs(layout: ArenaLayoutModel) -> void:
	var humans_root := Node3D.new()
	humans_root.name = "HumanSafetyDiscs"
	add_child(humans_root)

	for h in layout.get_human_discs():
		var item_id := str(h.get("id", "human"))
		var cx_in := float(h.get("cx_in", 40.0))
		var cy_in := float(h.get("cy_in", 24.0))
		var r_in := float(h.get("radius_in", 5.0))
		var hgt_in := float(h.get("height_in", 0.5))
		var r_m := r_in * IN_TO_M
		var h_m := hgt_in * IN_TO_M

		var body := StaticBody3D.new()
		body.name = "HumanDisc_%s" % item_id
		body.collision_layer = LAYER_HUMAN
		body.collision_mask = 0
		body.position = arena_in_to_world(cx_in, cy_in, 0.5 * hgt_in)
		body.set_meta("arena_kind", "human_disc")
		body.set_meta("item_id", item_id)
		body.add_to_group("human_obstacle")

		var cs := CollisionShape3D.new()
		var cyl := CylinderShape3D.new()
		cyl.radius = r_m
		cyl.height = h_m
		cs.shape = cyl
		body.add_child(cs)

		if not physics_only:
			var vis := asset_library.instantiate_visual(
				"human_safety_disc",
				Vector3(2.0 * r_m, h_m, 2.0 * r_m),
				Color.html("#e63946"),
				"medium",
				"cylinder",
				0.65,
				0.02
			)
			vis.position = Vector3(0.0, -0.5 * h_m, 0.0)
			body.add_child(vis)

		humans_root.add_child(body)
		_human_bodies.append(body)


func _build_physical_tires(world: RulesetWorld) -> void:
	var tires_root := Node3D.new()
	tires_root.name = "PhysicalSpareTires"
	add_child(tires_root)

	var start_c := Vector2(19.479, 39.0)
	if world.start_box_in.has("center_in"):
		start_c = world.start_box_in["center_in"]

	var tire_mass_kg := clampf(world.tire_mass_g * 0.001, 0.04, 0.25)
	var tire_mu := clampf(world.tire_ground_mu, 0.1, 1.5)
	var pit_fixture_on := world.pit_fixture_enabled

	var red_z_m := 0.045 + 0.002 + 0.004 + 0.5 * TIRE_THICKNESS_M + 0.0003
	var red_pos := arena_in_to_world(start_c.x + 0.082 * M_TO_IN, start_c.y, red_z_m * M_TO_IN)
	_red_tire = _create_tire_body("RedSpareTire", red_pos, Color.html("#d93829"), "red", 0, tire_mass_kg, tire_mu)
	tires_root.add_child(_red_tire)

	_blue_tire_source_box = world.assigned_box
	var box := world.get_pit_box(_blue_tire_source_box)
	if box.is_empty():
		box = {"x0": 1.0, "y0": 3.0, "x1": 13.0, "y1": 15.0}
	var box_cy := 0.5 * (float(box["y0"]) + float(box["y1"]))
	var blue_z_m := (RAIL_HEIGHT_M if pit_fixture_on else 0.0) + 0.5 * TIRE_THICKNESS_M + 0.0004
	var tire_off := world.get_physical_blue_tire_offset_in()
	var blue_pos := arena_in_to_world(float(box["x0"]) + 4.5 + tire_off.x, box_cy - 2.0 + tire_off.y, blue_z_m * M_TO_IN)
	_blue_tire = _create_tire_body("BlueSpareTire", blue_pos, Color.html("#2274e0"), "blue", _blue_tire_source_box, tire_mass_kg, tire_mu)
	if world.g02_tolerance_in > 0.0:
		var sp_shift: Dictionary = world.physical_perturbations.get("spare_tire_spawn", {})
		var tire_dyaw := float(sp_shift.get("dyaw_rad", 0.0))
		if absf(tire_dyaw) > 1e-8:
			_blue_tire.rotation = Vector3(0.0, tire_dyaw, 0.0)
	tires_root.add_child(_blue_tire)


func _create_tire_body(
	node_name: String,
	pos_world: Vector3,
	tint: Color,
	tire_color: String,
	source_box: int,
	mass_kg: float = TIRE_MASS_KG,
	ground_mu: float = TIRE_GROUND_MU
) -> RigidBody3D:
	var tire := RigidBody3D.new()
	tire.name = node_name
	tire.mass = mass_kg
	tire.continuous_cd = true
	tire.can_sleep = false
	tire.contact_monitor = true
	tire.max_contacts_reported = 16
	tire.linear_damp = 0.4
	tire.angular_damp = 0.6
	tire.collision_layer = LAYER_TIRE
	tire.collision_mask = LAYER_WORLD | LAYER_BARRIER | LAYER_ROBOT | LAYER_MECHANISM | LAYER_PLUSH | LAYER_TIRE
	tire.position = pos_world
	tire.set_meta("arena_kind", "tire")
	tire.set_meta("tire_color", tire_color)
	tire.set_meta("source_box", source_box)
	tire.set_meta("tire_od_m", TIRE_OD_M)
	tire.set_meta("tire_id_m", TIRE_ID_M)
	tire.set_meta("tire_height_m", TIRE_THICKNESS_M)
	tire.set_meta("tire_segments", TIRE_SEGMENTS)
	tire.set_meta("tire_mass_g", mass_kg * 1000.0)
	tire.set_meta("tire_ground_mu", ground_mu)
	tire.add_to_group("spare_tire")

	var pmat := PhysicsMaterial.new()
	pmat.friction = clampf(ground_mu, 0.1, 1.5)
	pmat.bounce = 0.0
	tire.physics_material_override = pmat

	# 12-segment convex compound hollow annulus (OD 68.18 mm, ID 40.30 mm bore, H 27.60 mm)
	var half_h := 0.5 * TIRE_THICKNESS_M
	var dtheta := TAU / float(TIRE_SEGMENTS)
	var r_in_v := TIRE_INNER_RADIUS_M / cos(0.5 * dtheta)
	var r_out_v := TIRE_RADIUS_M
	for seg_i in range(TIRE_SEGMENTS):
		var a0 := float(seg_i) * dtheta
		var a1 := float(seg_i + 1) * dtheta
		var c0 := cos(a0)
		var s0 := sin(a0)
		var c1 := cos(a1)
		var s1 := sin(a1)
		var pts := PackedVector3Array([
			Vector3(r_in_v * c0, -half_h, r_in_v * s0),
			Vector3(r_out_v * c0, -half_h, r_out_v * s0),
			Vector3(r_out_v * c1, -half_h, r_out_v * s1),
			Vector3(r_in_v * c1, -half_h, r_in_v * s1),
			Vector3(r_in_v * c0, half_h, r_in_v * s0),
			Vector3(r_out_v * c0, half_h, r_out_v * s0),
			Vector3(r_out_v * c1, half_h, r_out_v * s1),
			Vector3(r_in_v * c1, half_h, r_in_v * s1),
		])
		var convex := ConvexPolygonShape3D.new()
		convex.points = pts
		var cs := CollisionShape3D.new()
		cs.name = "Col_TireSeg_%02d" % seg_i
		cs.shape = convex
		tire.add_child(cs)

	if not physics_only:
		if AssetLibrary.normalize_visual_tier(asset_library.get_visual_tier()) == "tier1" and asset_library.has_tier1_asset("spare_tire_elastomer"):
			var vis := asset_library.instantiate_visual(
				"spare_tire_elastomer",
				Vector3(TIRE_OD_M, TIRE_THICKNESS_M, TIRE_OD_M),
				tint,
				"medium",
				"torus",
				0.72,
				0.05
			)
			vis.position = Vector3(0.0, -0.5 * TIRE_THICKNESS_M, 0.0)
			tire.add_child(vis)
		else:
			var annulus_vis := _build_hollow_annulus_visual(tint)
			tire.add_child(annulus_vis)
	return tire


func _build_hollow_annulus_visual(tint: Color) -> MeshInstance3D:
	var segs := 24
	var half_h := 0.5 * TIRE_THICKNESS_M
	var r_in := TIRE_INNER_RADIUS_M
	var r_out := TIRE_RADIUS_M
	var dtheta := TAU / float(segs)
	var st := SurfaceTool.new()
	st.begin(Mesh.PRIMITIVE_TRIANGLES)

	for i in range(segs):
		var a0 := float(i) * dtheta
		var a1 := float(i + 1) * dtheta
		var c0 := cos(a0)
		var s0 := sin(a0)
		var c1 := cos(a1)
		var s1 := sin(a1)

		var ti0 := Vector3(r_in * c0, half_h, r_in * s0)
		var ti1 := Vector3(r_in * c1, half_h, r_in * s1)
		var to0 := Vector3(r_out * c0, half_h, r_out * s0)
		var to1 := Vector3(r_out * c1, half_h, r_out * s1)

		var bi0 := Vector3(r_in * c0, -half_h, r_in * s0)
		var bi1 := Vector3(r_in * c1, -half_h, r_in * s1)
		var bo0 := Vector3(r_out * c0, -half_h, r_out * s0)
		var bo1 := Vector3(r_out * c1, -half_h, r_out * s1)

		# Top cap (+Y)
		st.set_normal(Vector3.UP)
		st.add_vertex(to0)
		st.set_normal(Vector3.UP)
		st.add_vertex(to1)
		st.set_normal(Vector3.UP)
		st.add_vertex(ti1)
		st.set_normal(Vector3.UP)
		st.add_vertex(to0)
		st.set_normal(Vector3.UP)
		st.add_vertex(ti1)
		st.set_normal(Vector3.UP)
		st.add_vertex(ti0)

		# Bottom cap (-Y)
		st.set_normal(Vector3.DOWN)
		st.add_vertex(bo0)
		st.set_normal(Vector3.DOWN)
		st.add_vertex(bi1)
		st.set_normal(Vector3.DOWN)
		st.add_vertex(bo1)
		st.set_normal(Vector3.DOWN)
		st.add_vertex(bo0)
		st.set_normal(Vector3.DOWN)
		st.add_vertex(bi0)
		st.set_normal(Vector3.DOWN)
		st.add_vertex(bi1)

		# Outer wall
		var no0 := Vector3(c0, 0.0, s0)
		var no1 := Vector3(c1, 0.0, s1)
		st.set_normal(no0)
		st.add_vertex(to0)
		st.set_normal(no0)
		st.add_vertex(bo0)
		st.set_normal(no1)
		st.add_vertex(bo1)
		st.set_normal(no0)
		st.add_vertex(to0)
		st.set_normal(no1)
		st.add_vertex(bo1)
		st.set_normal(no1)
		st.add_vertex(to1)

		# Inner bore wall
		var ni0 := Vector3(-c0, 0.0, -s0)
		var ni1 := Vector3(-c1, 0.0, -s1)
		st.set_normal(ni0)
		st.add_vertex(ti0)
		st.set_normal(ni1)
		st.add_vertex(bi1)
		st.set_normal(ni0)
		st.add_vertex(bi0)
		st.set_normal(ni0)
		st.add_vertex(ti0)
		st.set_normal(ni1)
		st.add_vertex(ti1)
		st.set_normal(ni1)
		st.add_vertex(bi1)

	var mi := MeshInstance3D.new()
	mi.name = "HollowAnnulusMesh"
	mi.set_meta("visual_tier", "tier0")
	mi.set_meta("asset_id", "spare_tire_elastomer")
	mi.mesh = st.commit()
	var mat := StandardMaterial3D.new()
	mat.albedo_color = tint
	mat.roughness = 0.72
	mat.metallic = 0.05
	mat.vertex_color_use_as_albedo = false
	mi.material_override = mat
	return mi


func _make_box_mesh(
	size_m: Vector3,
	albedo: Color,
	roughness: float,
	metallic: float,
	emission: Color = Color.BLACK,
	emission_energy: float = 0.0
) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	var box := BoxMesh.new()
	box.size = size_m
	mi.mesh = box

	var key := "%s|%.2f|%.2f|%s|%.2f" % [albedo.to_html(true), roughness, metallic, emission.to_html(true), emission_energy]
	var mat: StandardMaterial3D = _mat_cache.get(key, null) as StandardMaterial3D
	if mat == null:
		mat = StandardMaterial3D.new()
		mat.albedo_color = albedo
		mat.roughness = clampf(roughness, 0.05, 1.0)
		mat.metallic = clampf(metallic, 0.0, 1.0)
		mat.vertex_color_use_as_albedo = false
		if emission_energy > 0.0:
			mat.emission_enabled = true
			mat.emission = emission
			mat.emission_energy_multiplier = emission_energy
		_mat_cache[key] = mat
	mi.material_override = mat
	return mi


func _apply_lumber_texture_to_subtree(node: Node, col: Color, roughness: float) -> void:
	if node == null or _tex_lumber_albedo == null:
		return
	var key := "lumber|%s|%.2f" % [col.to_html(true), roughness]
	var mat: StandardMaterial3D = _mat_cache.get(key, null) as StandardMaterial3D
	if mat == null:
		mat = StandardMaterial3D.new()
		mat.albedo_color = col
		mat.albedo_texture = _tex_lumber_albedo
		mat.normal_enabled = true
		mat.normal_texture = _tex_lumber_normal
		mat.normal_scale = 0.45
		mat.roughness = clampf(roughness, 0.05, 1.0)
		mat.metallic = 0.02
		mat.uv1_triplanar = true
		mat.uv1_scale = Vector3(2.4, 2.4, 2.4)
		mat.vertex_color_use_as_albedo = false
		_mat_cache[key] = mat
	var stack: Array[Node] = [node]
	while not stack.is_empty():
		var cur: Node = stack.pop_back()
		if cur is MeshInstance3D:
			(cur as MeshInstance3D).material_override = mat
		for ch in cur.get_children():
			stack.append(ch)


func _make_contact_shadow_quad(w_m: float, d_m: float) -> MeshInstance3D:
	var mi := MeshInstance3D.new()
	mi.name = "ContactShadowDecal"
	var qm := QuadMesh.new()
	qm.size = Vector2(w_m, d_m)
	mi.mesh = qm
	mi.rotation_degrees = Vector3(-90.0, 0.0, 0.0)
	mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
	var mat: StandardMaterial3D = _mat_cache.get("contact_shadow", null) as StandardMaterial3D
	if mat == null:
		mat = StandardMaterial3D.new()
		mat.albedo_color = Color.WHITE
		mat.albedo_texture = _tex_contact_shadow
		mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
		mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
		mat.depth_draw_mode = BaseMaterial3D.DEPTH_DRAW_DISABLED
		mat.vertex_color_use_as_albedo = false
		_mat_cache["contact_shadow"] = mat
	mi.material_override = mat
	return mi
