class_name QualityManager
extends Node

signal preset_changed(preset: String)

const VALID_PRESETS: Array[String] = ["low", "medium", "high"]

const PRESETS := {
	"low": {
		"preset": "low",
		"shadow_enabled": false,
		"shadow_mode": DirectionalLight3D.SHADOW_ORTHOGONAL,
		"shadow_max_distance": 12.0,
		"shadow_atlas_size": 1024,
		"glow_enabled": false,
		"glow_intensity": 0.0,
		"fog_enabled": false,
		"fog_density": 0.0,
		"tonemap_mode": Environment.TONE_MAPPER_ACES,
		"tonemap_exposure": 1.05,
		"detail_props_visible": false,
		"interior_shadows_enabled": false,
		"msaa_3d": Viewport.MSAA_DISABLED,
		"scaling_3d_scale": 0.85,
	},
	"medium": {
		"preset": "medium",
		"shadow_enabled": true,
		"shadow_mode": DirectionalLight3D.SHADOW_PARALLEL_2_SPLITS,
		"shadow_max_distance": 10.5,
		"shadow_atlas_size": 2048,
		"glow_enabled": true,
		"glow_intensity": 0.20,
		"fog_enabled": false,
		"fog_density": 0.0,
		"tonemap_mode": Environment.TONE_MAPPER_ACES,
		"tonemap_exposure": 0.96,
		"detail_props_visible": true,
		"interior_shadows_enabled": false,
		"msaa_3d": Viewport.MSAA_2X,
		"scaling_3d_scale": 1.0,
	},
	"high": {
		"preset": "high",
		"shadow_enabled": true,
		"shadow_mode": DirectionalLight3D.SHADOW_PARALLEL_2_SPLITS,
		"shadow_max_distance": 11.5,
		"shadow_atlas_size": 4096,
		"glow_enabled": true,
		"glow_intensity": 0.22,
		"fog_enabled": false,
		"fog_density": 0.0,
		"tonemap_mode": Environment.TONE_MAPPER_ACES,
		"tonemap_exposure": 0.96,
		"detail_props_visible": true,
		"interior_shadows_enabled": false,
		"msaa_3d": Viewport.MSAA_4X,
		"scaling_3d_scale": 1.0,
	},
}

var current_preset: String = "medium"
var last_lod_nodes_updated: int = 0
var last_software_clamped: bool = false
var last_video_adapter_name: String = ""
var last_applied_spec: Dictionary = {}


func _is_headless() -> bool:
	return DisplayServer.get_name() == "headless"


func normalize_preset(preset: String) -> String:
	var clean := preset.strip_edges().to_lower()
	if clean == "med":
		clean = "medium"
	if VALID_PRESETS.has(clean):
		return clean
	return "medium"


func get_preset_spec(preset: String) -> Dictionary:
	var key := normalize_preset(preset)
	return (PRESETS[key] as Dictionary).duplicate(true)


static func is_software_rasterizer(adapter_name: String) -> bool:
	var low := adapter_name.strip_edges().to_lower()
	if low.is_empty():
		return false
	if low.contains("swiftshader") or low.contains("llvmpipe") or low.contains("softpipe") or low.contains("lavapipe"):
		return true
	if low.contains("microsoft basic render"):
		return true
	return false


func detect_video_adapter_name() -> String:
	var adapter := RenderingServer.get_video_adapter_name()
	return adapter if adapter != null else ""


func get_effective_preset_spec(preset: String, adapter_override: String = "") -> Dictionary:
	var key := normalize_preset(preset)
	var cfg := (PRESETS[key] as Dictionary).duplicate(true)
	var adapter := adapter_override if not adapter_override.is_empty() else detect_video_adapter_name()
	var clamped := false
	if key == "high" and is_software_rasterizer(adapter):
		cfg["msaa_3d"] = mini(int(cfg["msaa_3d"]), Viewport.MSAA_2X)
		cfg["shadow_atlas_size"] = mini(int(cfg["shadow_atlas_size"]), 2048)
		clamped = true
	cfg["software_rasterizer_clamped"] = clamped
	cfg["video_adapter_name"] = adapter
	return cfg


func get_current_preset() -> String:
	return current_preset


func detect_default_preset() -> String:
	if _is_headless():
		return "medium"
	var is_web := OS.has_feature("web")
	var is_mobile := (
		OS.has_feature("mobile")
		or OS.has_feature("ios")
		or OS.has_feature("android")
		or OS.has_feature("web_ios")
		or OS.has_feature("web_android")
	)
	if is_mobile:
		if is_web:
			var screen_size := DisplayServer.screen_get_size()
			if maxi(screen_size.x, screen_size.y) >= 1200:
				return "medium"
			return "low"
		return "medium"
	if is_web:
		# Desktop WebGL2 renders our <10k-tri scene at full 60 fps in High tier, unlocking LOD0_High
		# robot/plush detail meshes, crisp 4x MSAA, and sharp 11.5 m workshop shadows.
		return "high"
	return "high"


func apply_preset(
	preset: String,
	env: WorldEnvironment = null,
	sun: DirectionalLight3D = null,
	world_root: Node = null,
	adapter_override: String = ""
) -> Dictionary:
	var norm_preset := normalize_preset(preset)
	var cfg: Dictionary = get_effective_preset_spec(norm_preset, adapter_override)
	current_preset = norm_preset
	last_software_clamped = bool(cfg.get("software_rasterizer_clamped", false))
	last_video_adapter_name = str(cfg.get("video_adapter_name", ""))
	last_applied_spec = cfg.duplicate(true)

	if world_root != null:
		if env == null:
			if world_root.has_method("get_world_environment"):
				env = world_root.call("get_world_environment") as WorldEnvironment
			if env == null:
				env = _find_first_node_of_type(world_root, "WorldEnvironment") as WorldEnvironment
		if sun == null:
			if world_root.has_method("get_sun_light"):
				sun = world_root.call("get_sun_light") as DirectionalLight3D
			if sun == null:
				sun = _find_first_node_of_type(world_root, "DirectionalLight3D") as DirectionalLight3D

	if sun != null:
		sun.shadow_enabled = bool(cfg["shadow_enabled"])
		sun.directional_shadow_mode = int(cfg["shadow_mode"])
		sun.directional_shadow_max_distance = float(cfg["shadow_max_distance"])
		sun.shadow_bias = 0.02
		sun.shadow_normal_bias = 0.85
		sun.shadow_blur = 1.6

	if env != null:
		if env.environment == null:
			env.environment = Environment.new()
		var e: Environment = env.environment
		e.tonemap_mode = int(cfg["tonemap_mode"])
		e.tonemap_exposure = float(cfg["tonemap_exposure"])
		e.glow_enabled = bool(cfg["glow_enabled"])
		e.glow_intensity = float(cfg["glow_intensity"])
		e.glow_bloom = 0.06 if e.glow_enabled else 0.0
		e.fog_enabled = bool(cfg["fog_enabled"])
		e.fog_density = float(cfg["fog_density"])
		e.ssao_enabled = false
		e.sdfgi_enabled = false

	last_lod_nodes_updated = 0
	if world_root != null:
		_apply_world_lod_and_lights(world_root, cfg)

	if not _is_headless() and is_inside_tree():
		_apply_viewport_and_renderer_settings(cfg)

	preset_changed.emit(current_preset)
	return cfg


func _apply_world_lod_and_lights(world_root: Node, cfg: Dictionary) -> void:
	var show_details := bool(cfg["detail_props_visible"])
	var interior_shadows := bool(cfg["interior_shadows_enabled"])
	var stack: Array[Node] = [world_root]
	while not stack.is_empty():
		var cur: Node = stack.pop_back()
		if cur is Node3D and cur.is_in_group("quality_detail_prop"):
			(cur as Node3D).visible = show_details
		elif cur is OmniLight3D and cur.has_meta("high_tier_shadow"):
			(cur as OmniLight3D).shadow_enabled = interior_shadows and bool(cur.get_meta("high_tier_shadow", false))
		for ch in cur.get_children():
			stack.append(ch)
	var norm_preset := normalize_preset(str(cfg.get("preset", current_preset)))
	last_lod_nodes_updated = AssetLibrary.apply_lod_tier_to_subtree(world_root, norm_preset)


func _apply_viewport_and_renderer_settings(cfg: Dictionary) -> void:
	var vp := get_viewport()
	if vp != null:
		vp.msaa_3d = int(cfg["msaa_3d"])
		vp.scaling_3d_scale = float(cfg["scaling_3d_scale"])
	var atlas_sz := int(cfg["shadow_atlas_size"])
	RenderingServer.directional_shadow_atlas_set_size(atlas_sz, true)


func _find_first_node_of_type(root_node: Node, type_name: String) -> Node:
	var stack: Array[Node] = [root_node]
	while not stack.is_empty():
		var cur: Node = stack.pop_back()
		if cur.is_class(type_name):
			return cur
		for ch in cur.get_children():
			stack.append(ch)
	return null
