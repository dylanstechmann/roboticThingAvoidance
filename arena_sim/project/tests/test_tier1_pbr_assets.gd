extends RefCounted

const MANIFEST_PATH := "res://data/assets-manifest.json"
const MAX_TOTAL_PACK_BYTES := 5242880  # 5 * 1024 * 1024 (< 5 MB strict cap)

const REQUIRED_TIER1_IDS: Array[String] = [
	"workshop_table_4x8",
	"robot_chassis_square10",
	"robot_chassis_round10",
	"motor_37d70l_16mm",
	"wheel_60mm",
	"wheel_80mm",
	"wheel_90mm",
	"ball_caster",
	"lift_mast_assembly",
	"fork_and_gate_54mm",
	"roller_scoop_intake",
	"sensor_bar_tof_cam",
	"plush_vehicle_guide",
	"plush_vehicle_small",
	"human_safety_disc",
	"spare_tire_elastomer",
	"pit_rail_fixture",
	"apriltag_flag_post",
	"electronics_pack",
	"chassis_risers",
	"wheel_hub",
	"camera_module",
	"flag_servo",
	"gate_54mm_bar",
	"beveled_wedge_scoop",
	"bore_mandrel_assembly",
]


func run(t: TestHarness) -> void:
	_test_manifest_hashes_budget_and_path_hygiene(t)
	_test_asset_library_loads_all_18_glbs_lods_and_ao(t)
	_test_tier_toggle_preserves_jolt_colliders_and_zero_leaks(t)


func _test_manifest_hashes_budget_and_path_hygiene(t: TestHarness) -> void:
	var forbidden_ws := "/" + "workspace/"
	var forbidden_home := "/" + "home/" + "vscode/"
	var forbidden_users := "/" + "Users/"

	var manifest_text := FileAccess.get_file_as_string(MANIFEST_PATH)
	t.assert_true(not manifest_text.is_empty(), "res://data/assets-manifest.json must exist and be non-empty")
	if manifest_text.is_empty():
		return

	var low_manifest := manifest_text.to_lower()
	t.assert_true(
		not manifest_text.contains(forbidden_ws)
		and not manifest_text.contains(forbidden_home)
		and not manifest_text.contains(forbidden_users)
		and not low_manifest.contains(".step")
		and not low_manifest.contains(".f3d"),
		"assets-manifest.json contains zero host paths or vendor CAD extensions"
	)

	var parsed: Variant = JSON.parse_string(manifest_text)
	t.assert_true(parsed is Dictionary, "assets-manifest.json parses as Dictionary")
	if not (parsed is Dictionary):
		return
	var manifest := parsed as Dictionary
	t.assert_eq(str(manifest.get("schema", "")), "arena-sim/assets-manifest/1", "manifest schema is arena-sim/assets-manifest/1")

	var assets_var: Variant = manifest.get("assets", null)
	t.assert_true(assets_var is Dictionary, "manifest contains assets Dictionary")
	if not (assets_var is Dictionary):
		return
	var assets := assets_var as Dictionary

	var total_bytes := 0
	for aid in REQUIRED_TIER1_IDS:
		t.assert_true(assets.has(aid), "manifest includes required asset: %s" % aid)
		if not assets.has(aid):
			continue
		var entry: Dictionary = assets[aid]
		var glb_path := str(entry.get("tier1_glb", ""))
		t.assert_true(
			glb_path == "res://assets/tier1/%s.glb" % aid,
			"tier1_glb path matches expected path for %s" % aid
		)
		t.assert_true(FileAccess.file_exists(glb_path), "tier1_glb exists on disk: %s" % glb_path)

		var expected_sha := str(entry.get("tier1_sha256", ""))
		t.assert_true(_is_hex_sha256(expected_sha), "tier1_sha256 is 64 lowercase hex chars on %s" % aid)
		var expected_bytes := int(entry.get("tier1_bytes", 0))
		t.assert_gt(float(expected_bytes), 0.0, "tier1_bytes > 0 on %s" % aid)

		if FileAccess.file_exists(glb_path):
			var raw := FileAccess.get_file_as_bytes(glb_path)
			t.assert_eq(raw.size(), expected_bytes, "tier1_bytes matches file size on %s" % aid)
			total_bytes += raw.size()
			t.assert_eq(_sha256_bytes(raw), expected_sha, "tier1_sha256 matches actual file SHA-256 on %s" % aid)

		t.assert_eq(str(entry.get("provenance", "")), "open_source_procedural_blender", "provenance is open_source_procedural_blender on %s" % aid)

		var lod_dists: Variant = entry.get("lod_distances_m", null)
		t.assert_true(lod_dists is Array and (lod_dists as Array).size() == 3, "lod_distances_m has 3 values on %s" % aid)
		if lod_dists is Array and (lod_dists as Array).size() == 3:
			var d0 := float((lod_dists as Array)[0])
			var d1 := float((lod_dists as Array)[1])
			var d2 := float((lod_dists as Array)[2])
			t.assert_near(d0, 0.0, 1e-4, "lod_distances_m[0] == 0.0 on %s" % aid)
			t.assert_gt(d1, d0, "lod_distances_m[1] > lod_distances_m[0] on %s" % aid)
			t.assert_gt(d2, d1, "lod_distances_m[2] > lod_distances_m[1] on %s" % aid)

		var lod_tris: Variant = entry.get("lod_tris", null)
		t.assert_true(lod_tris is Dictionary, "lod_tris dict present on %s" % aid)
		if lod_tris is Dictionary:
			var lt := lod_tris as Dictionary
			var t0 := int(lt.get("lod0", 0))
			var t1 := int(lt.get("lod1", 0))
			var t2 := int(lt.get("lod2", 0))
			t.assert_gt(float(t2), 0.0, "lod2 > 0 on %s" % aid)
			t.assert_true(t0 > t1 and t1 > t2, "lod0 > lod1 > lod2 strictly monotonic on %s" % aid)

		var aabb_arr: Variant = entry.get("aabb_m", null)
		t.assert_true(aabb_arr is Array and (aabb_arr as Array).size() == 3, "aabb_m has 3 extents on %s" % aid)
		if aabb_arr is Array and (aabb_arr as Array).size() == 3:
			for axis_i in range(3):
				t.assert_gt(float((aabb_arr as Array)[axis_i]), 0.0, "aabb_m[%d] > 0 on %s" % [axis_i, aid])

	t.assert_true(
		total_bytes > 0 and total_bytes < MAX_TOTAL_PACK_BYTES,
		"total Tier-1 .glb pack size (%d bytes) strictly < 5 MB (%d bytes)" % [total_bytes, MAX_TOTAL_PACK_BYTES]
	)

	# Verify procedural AprilTag 41h12 IDs 1-3 textures exist
	for tag_id in [1, 2, 3]:
		var tex_path := "res://assets/textures/apriltag_41h12_id%d.png" % tag_id
		t.assert_true(FileAccess.file_exists(tex_path), "procedural AprilTag 41h12 texture exists: %s" % tex_path)

	# Verify pipeline files exist and contain zero host path leaks
	var repo_root := ProjectSettings.globalize_path("res://").path_join("../..").simplify_path()
	for rel_file in [
		"arena_sim/assets_pipeline/build_assets.py",
		"arena_sim/assets_pipeline/README.md",
		"arena_sim/tools/build_tier1_assets.sh",
	]:
		var abs_path := repo_root.path_join(rel_file)
		var content := FileAccess.get_file_as_string(abs_path)
		t.assert_true(not content.is_empty(), "pipeline file exists and non-empty: %s" % rel_file)
		t.assert_true(
			not content.contains(forbidden_ws)
			and not content.contains(forbidden_home)
			and not content.contains(forbidden_users),
			"zero host paths in %s" % rel_file
		)


func _test_asset_library_loads_all_18_glbs_lods_and_ao(t: TestHarness) -> void:
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var lib := AssetLibrary.new()
	t.assert_eq(lib.get_visual_tier(), "tier1", "AssetLibrary defaults to tier1")

	var loaded_count := lib.preload_tier1_assets()
	t.assert_true(loaded_count >= 26, "AssetLibrary preloads >= 26 Tier-1 .glb scenes (got %d)" % loaded_count)
	t.assert_true(lib.get_tier1_loaded_count() >= 26, "get_tier1_loaded_count() >= 26")

	for aid in REQUIRED_TIER1_IDS:
		t.assert_true(lib.has_tier1_asset(aid), "has_tier1_asset(%s) == true" % aid)
		var entry := lib.get_manifest_entry(aid)
		var vis := lib.instantiate_visual(aid, Vector3.ZERO, Color.WHITE, "high")
		t.assert_not_null(vis, "instantiate_visual succeeds for %s" % aid)
		if vis == null:
			continue

		t.assert_eq(str(vis.get_meta("visual_tier", "")), "tier1", "visual_tier meta is tier1 on %s" % aid)
		t.assert_eq(str(vis.get_meta("asset_id", "")), aid, "asset_id meta matches %s" % aid)
		t.assert_eq(_count_physics_nodes(vis), 0, "Tier-1 visual contains zero physics/collider nodes on %s" % aid)

		var lod0 := _find_lod_mesh(vis, "LOD0_High")
		var lod1 := _find_lod_mesh(vis, "LOD1_Medium")
		var lod2 := _find_lod_mesh(vis, "LOD2_Low")
		t.assert_not_null(lod0, "LOD0_High present in %s" % aid)
		t.assert_not_null(lod1, "LOD1_Medium present in %s" % aid)
		t.assert_not_null(lod2, "LOD2_Low present in %s" % aid)

		var tris: Array[int] = []
		for pair in [["LOD0_High", lod0], ["LOD1_Medium", lod1], ["LOD2_Low", lod2]]:
			var lname := str(pair[0])
			var mi := pair[1] as MeshInstance3D
			if mi == null or mi.mesh == null:
				tris.append(0)
				continue
			var sc := mi.mesh.get_surface_count()
			t.assert_true(sc >= 1, "%s %s has >= 1 surface" % [aid, lname])
			var tri_cnt := 0
			for s_idx in range(sc):
				var arrays := mi.mesh.surface_get_arrays(s_idx)
				var has_col := (
					arrays.size() > Mesh.ARRAY_COLOR
					and arrays[Mesh.ARRAY_COLOR] != null
					and (arrays[Mesh.ARRAY_COLOR] as PackedColorArray).size() > 0
				)
				t.assert_true(has_col, "%s %s surface %d has baked COLOR_0 vertex AO" % [aid, lname, s_idx])
				var active_mat := mi.get_active_material(s_idx)
				t.assert_true(
					active_mat is StandardMaterial3D and (active_mat as StandardMaterial3D).vertex_color_use_as_albedo,
					"%s %s surface %d enables vertex_color_use_as_albedo" % [aid, lname, s_idx]
				)
				var idx_arr: Variant = arrays[Mesh.ARRAY_INDEX] if arrays.size() > Mesh.ARRAY_INDEX else null
				if idx_arr is PackedInt32Array and (idx_arr as PackedInt32Array).size() > 0:
					tri_cnt += (idx_arr as PackedInt32Array).size() / 3
				elif arrays.size() > Mesh.ARRAY_VERTEX and arrays[Mesh.ARRAY_VERTEX] is PackedVector3Array:
					tri_cnt += (arrays[Mesh.ARRAY_VERTEX] as PackedVector3Array).size() / 3
			tris.append(tri_cnt)

		if tris.size() == 3:
			t.assert_true(
				tris[0] > tris[1] and tris[1] > tris[2] and tris[2] > 0,
				"%s imported mesh tris strictly monotonic (%d > %d > %d > 0)" % [aid, tris[0], tris[1], tris[2]]
			)
			var lt: Dictionary = entry.get("lod_tris", {})
			if not lt.is_empty():
				t.assert_eq(tris[0], int(lt.get("lod0", -1)), "%s LOD0 tris match manifest" % aid)
				t.assert_eq(tris[1], int(lt.get("lod1", -1)), "%s LOD1 tris match manifest" % aid)
				t.assert_eq(tris[2], int(lt.get("lod2", -1)), "%s LOD2 tris match manifest" % aid)

		if lod0 != null and lod0.mesh != null:
			var aabb := _transformed_aabb(vis, lod0)
			t.assert_near(aabb.position.y, 0.0, 0.005, "%s LOD0 bottom flush at y=0" % aid)
			var center := aabb.position + aabb.size * 0.5
			t.assert_near(center.x, 0.0, 0.005, "%s LOD0 centered on X" % aid)
			t.assert_near(center.z, 0.0, 0.005, "%s LOD0 centered on Z" % aid)
			var m_aabb: Array = entry.get("aabb_m", [])
			if m_aabb.size() == 3:
				t.assert_near(aabb.size.x, float(m_aabb[0]), 0.005, "%s AABB size.x matches manifest" % aid)
				t.assert_near(aabb.size.y, float(m_aabb[1]), 0.005, "%s AABB size.y matches manifest" % aid)
				t.assert_near(aabb.size.z, float(m_aabb[2]), 0.005, "%s AABB size.z matches manifest" % aid)
			for pair_lod in [["LOD1_Medium", lod1], ["LOD2_Low", lod2]]:
				var l_name := str(pair_lod[0])
				var l_mi := pair_lod[1] as MeshInstance3D
				if l_mi != null and l_mi.mesh != null:
					var laabb := _transformed_aabb(vis, l_mi)
					var lc := laabb.position + laabb.size * 0.5
					t.assert_near(laabb.position.y, 0.0, 0.002, "%s %s bottom flush at y=0" % [aid, l_name])
					t.assert_true(
						absf(lc.x - center.x) <= 0.003,
						"%s %s center.x aligned with LOD0 (drift=%.5f m <= 0.003)" % [aid, l_name, absf(lc.x - center.x)]
					)
					t.assert_true(
						absf(lc.z - center.z) <= 0.003,
						"%s %s center.z aligned with LOD0 (drift=%.5f m <= 0.003)" % [aid, l_name, absf(lc.z - center.z)]
					)

		# Verify LOD visibility range bindings across high / medium / low quality tiers
		if lod0 != null and lod1 != null and lod2 != null:
			t.assert_eq(AssetLibrary.apply_lod_tier_to_subtree(vis, "high"), 3, "high updates 3 LODs on %s" % aid)
			t.assert_true(lod0.visible and lod1.visible and lod2.visible, "high enables LOD0/LOD1/LOD2 ranges on %s" % aid)
			t.assert_lt(lod0.visibility_range_end, lod1.visibility_range_end, "LOD0 range < LOD1 range on %s" % aid)
			t.assert_lt(lod1.visibility_range_end, lod2.visibility_range_end, "LOD1 range < LOD2 range on %s" % aid)

			t.assert_eq(AssetLibrary.apply_lod_tier_to_subtree(vis, "medium"), 3, "medium updates 3 LODs on %s" % aid)
			t.assert_true(not lod0.visible and lod1.visible and lod2.visible, "medium uses LOD1/LOD2 on %s" % aid)

			t.assert_eq(AssetLibrary.apply_lod_tier_to_subtree(vis, "low"), 3, "low updates 3 LODs on %s" % aid)
			t.assert_true(not lod0.visible and not lod1.visible and lod2.visible, "low uses LOD2 only on %s" % aid)

		vis.free()

	# Verify AprilTag signboard has embedded high-contrast textures and zero coplanar Z-fighting
	var tag_vis := lib.instantiate_visual("apriltag_flag_post", Vector3(0.012, 0.075, 0.075), Color.WHITE, "high")
	if tag_vis != null:
		var saw_tag_tex := false
		for lname in ["LOD0_High", "LOD1_Medium", "LOD2_Low"]:
			var tag_mi := _find_lod_mesh(tag_vis, lname)
			t.assert_not_null(tag_mi, "apriltag_flag_post %s present" % lname)
			if tag_mi == null or tag_mi.mesh == null:
				continue
			var max_solid_front_clearance := 999.0
			var max_solid_rear_clearance := 999.0
			for s_idx in range(tag_mi.mesh.get_surface_count()):
				var mat := tag_mi.get_active_material(s_idx) as StandardMaterial3D
				var arrays := tag_mi.mesh.surface_get_arrays(s_idx)
				var verts: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX] if arrays.size() > Mesh.ARRAY_VERTEX else PackedVector3Array()
				if mat != null and mat.albedo_texture != null:
					saw_tag_tex = true
				else:
					for v in verts:
						# Quad sits at fx = -0.006 and bx = +0.006; solid backing/frame must stay inset >= 0.25 mm
						max_solid_front_clearance = minf(max_solid_front_clearance, v.x - (-0.006))
						max_solid_rear_clearance = minf(max_solid_rear_clearance, 0.006 - v.x)
			t.assert_true(
				max_solid_front_clearance >= 0.00025,
				"apriltag_flag_post %s solid geometry inset >= 0.25 mm behind front -X tag quad (clearance=%.5f m)" % [lname, max_solid_front_clearance]
			)
			if lname != "LOD2_Low":
				t.assert_true(
					max_solid_rear_clearance >= 0.00025,
					"apriltag_flag_post %s solid geometry inset >= 0.25 mm behind rear +X tag quad (clearance=%.5f m)" % [lname, max_solid_rear_clearance]
				)
		t.assert_true(saw_tag_tex, "apriltag_flag_post embeds high-contrast AprilTag texture")
		tag_vis.free()

	# Verify robot_chassis_round10 stays circular (zero oval stretch, zero nibs, concentric origin, consistent LOD bounds)
	var round_vis := lib.instantiate_visual("robot_chassis_round10", Vector3(0.254, 0.008, 0.254), Color.DIM_GRAY, "high")
	if round_vis != null:
		var round_entry := lib.get_manifest_entry("robot_chassis_round10")
		t.assert_true(bool(round_entry.get("preserve_radial_symmetry", false)), "robot_chassis_round10 declares preserve_radial_symmetry")
		var fit_pivot := round_vis.get_node_or_null("FitPivot") as Node3D
		t.assert_not_null(fit_pivot, "robot_chassis_round10 has FitPivot")
		if fit_pivot != null:
			t.assert_near(fit_pivot.scale.x, fit_pivot.scale.z, 1e-5, "robot_chassis_round10 FitPivot scales X and Z uniformly (no ovalization)")
			t.assert_near(fit_pivot.scale.x, 1.0, 1e-4, "robot_chassis_round10 FitPivot scale == 1.0")
			t.assert_near(fit_pivot.position.x, 0.0, 1e-5, "robot_chassis_round10 preserves true circle center X == 0")
			t.assert_near(fit_pivot.position.z, 0.0, 1e-5, "robot_chassis_round10 preserves true circle center Z == 0")
		var lod0_r := _transformed_aabb(round_vis, _find_lod_mesh(round_vis, "LOD0_High"))
		for lname in ["LOD0_High", "LOD1_Medium", "LOD2_Low"]:
			var r_mi := _find_lod_mesh(round_vis, lname)
			t.assert_not_null(r_mi, "robot_chassis_round10 %s exists" % lname)
			if r_mi != null and r_mi.mesh != null:
				var ra := _transformed_aabb(round_vis, r_mi)
				t.assert_near(ra.position.x, -0.127, 0.0005, "robot_chassis_round10 %s min_x == -0.127" % lname)
				t.assert_near(ra.position.z, -0.127, 0.0005, "robot_chassis_round10 %s min_z == -0.127" % lname)
				t.assert_near(ra.position.z + ra.size.z, 0.127, 0.0005, "robot_chassis_round10 %s max_z == +0.127" % lname)
				t.assert_near(ra.size.z, 0.254, 0.0005, "robot_chassis_round10 %s full 0.254 m Y/Z diameter" % lname)
				t.assert_true(absf(ra.size.x - lod0_r.size.x) <= 0.0005, "robot_chassis_round10 %s X span matches LOD0" % lname)
				# Confirm zero rim nib artifacts outside r=0.127
				var max_rad := 0.0
				for s_idx in range(r_mi.mesh.get_surface_count()):
					var arrays := r_mi.mesh.surface_get_arrays(s_idx)
					var verts: PackedVector3Array = arrays[Mesh.ARRAY_VERTEX] if arrays.size() > Mesh.ARRAY_VERTEX else PackedVector3Array()
					for v in verts:
						max_rad = maxf(max_rad, Vector2(v.x, v.z).length())
				t.assert_true(max_rad <= 0.12705, "robot_chassis_round10 %s max vertex radius <= 0.127 m (got %.5f)" % [lname, max_rad])
		round_vis.free()

	# Verify Red vs Blue spare tire distinct tinting
	var red_vis := lib.instantiate_visual("spare_tire_elastomer", Vector3(0.06818, 0.0276, 0.06818), Color.html("#d93829"), "high")
	var blue_vis := lib.instantiate_visual("spare_tire_elastomer", Vector3(0.06818, 0.0276, 0.06818), Color.html("#2274e0"), "high")
	if red_vis != null and blue_vis != null:
		var r_lod0 := _find_lod_mesh(red_vis, "LOD0_High")
		var b_lod0 := _find_lod_mesh(blue_vis, "LOD0_High")
		var r_col := _primary_surface_albedo_color(r_lod0)
		var b_col := _primary_surface_albedo_color(b_lod0)
		t.assert_gt(r_col.r, r_col.b + 0.3, "RedSpareTire Tier-1 elastomer tinted red")
		t.assert_gt(b_col.b, b_col.r + 0.3, "BlueSpareTire Tier-1 elastomer tinted blue")
	if red_vis != null:
		red_vis.free()
	if blue_vis != null:
		blue_vis.free()

	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "AssetLibrary Tier-1 instantiation leaks zero orphan nodes")


func _test_tier_toggle_preserves_jolt_colliders_and_zero_leaks(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	t.assert_not_null(catalog, "catalog loads")
	if catalog == null:
		return

	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var lib := AssetLibrary.new()
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var layout := ArenaLayoutModel.from_world(world)
	layout.add_item({"id": "H_t7", "kind": "human_disc", "cx_in": 38.0, "cy_in": 24.0})
	layout.add_item({"id": "P_small_t7", "kind": "plush_small", "cx_in": 60.0, "cy_in": 36.0})

	var arena := ArenaBuilder.new()
	arena.set_asset_library(lib)
	t.tree.root.add_child(arena)
	arena.rebuild_arena(world, layout, true, true)

	var robot := RobotRig3D.new()
	robot.set_asset_library(lib)
	robot.set_arena_refs(arena)
	t.tree.root.add_child(robot)
	var cfg := RobotConfig.default_config(catalog)
	robot.rebuild_from_config(cfg, Vector3(19.479, 39.0, 0.0), arena.get_arena_surface_y())

	t.assert_gt(lib.get_tier1_loaded_count(), 0, "ArenaBuilder + RobotRig3D load Tier-1 .glb assets")

	var arena_sig_t1 := _snapshot_colliders(arena)
	var robot_sig_t1 := _snapshot_colliders(robot)
	t.assert_gt(arena_sig_t1.size(), 5, "ArenaBuilder has Jolt colliders")
	t.assert_gt(robot_sig_t1.size(), 5, "RobotRig3D has Jolt colliders")

	# Toggle Tier-1 -> Tier-0 -> Tier-1 and verify strict Jolt collider invariance
	arena.set_visual_tier("tier0")
	robot.set_visual_tier("tier0")
	var arena_sig_t0 := _snapshot_colliders(arena)
	var robot_sig_t0 := _snapshot_colliders(robot)
	t.assert_eq(arena_sig_t0, arena_sig_t1, "ArenaBuilder Jolt CollisionShape3D nodes strictly identical in tier0")
	t.assert_eq(robot_sig_t0, robot_sig_t1, "RobotRig3D Jolt CollisionShape3D nodes strictly identical in tier0")

	arena.set_visual_tier("tier1")
	robot.set_visual_tier("tier1")
	var arena_sig_restored := _snapshot_colliders(arena)
	var robot_sig_restored := _snapshot_colliders(robot)
	t.assert_eq(arena_sig_restored, arena_sig_t1, "ArenaBuilder Jolt CollisionShape3D nodes strictly identical after tier1 restore")
	t.assert_eq(robot_sig_restored, robot_sig_t1, "RobotRig3D Jolt CollisionShape3D nodes strictly identical after tier1 restore")

	# Verify round_10in + compliant_roller_scoop + 60mm/90mm wheels also toggle cleanly with identical colliders
	var cfg_alt := RobotConfig.default_config(catalog)
	cfg_alt.apply_patch({"chassis_id": "round_10in", "wheel_id": "90mm_wide", "mechanism_id": "compliant_roller_scoop"})
	robot.rebuild_from_config(cfg_alt, Vector3(19.479, 39.0, 0.0), arena.get_arena_surface_y())
	var alt_sig_t1 := _snapshot_colliders(robot)
	var alt_parts := robot.get_part_nodes()
	if alt_parts.has("deck"):
		var deck_root := alt_parts["deck"] as Node3D
		var deck_pivot := deck_root.get_node_or_null("FitPivot") as Node3D
		t.assert_not_null(deck_pivot, "round_10in deck visual uses Tier-1 FitPivot")
		if deck_pivot != null:
			t.assert_near(deck_pivot.scale.x, deck_pivot.scale.z, 1e-5, "RobotRig3D round_10in deck visual stays circular (scale.x == scale.z)")
			t.assert_near(deck_pivot.position.x, 0.0, 1e-5, "RobotRig3D round_10in deck visual keeps circle center aligned with Col_ChassisRoundDeck")
	robot.set_visual_tier("tier0")
	t.assert_eq(_snapshot_colliders(robot), alt_sig_t1, "round_10in + roller_scoop Jolt colliders invariant in tier0")
	robot.set_visual_tier("tier1")
	t.assert_eq(_snapshot_colliders(robot), alt_sig_t1, "round_10in + roller_scoop Jolt colliders invariant after tier1 restore")

	# Verify beveled_wedge_roller_scoop & bore_mandrel_fork dedicated Tier-1 PBR visuals preserve Jolt colliders on tier toggle
	for mech_check in [
		{"mech": "beveled_wedge_roller_scoop", "part": "wedge_scoop", "asset": "beveled_wedge_scoop"},
		{"mech": "bore_mandrel_fork", "part": "forks", "asset": "bore_mandrel_assembly"},
	]:
		var cfg_bf := RobotConfig.default_config(catalog)
		cfg_bf.apply_patch({"chassis_id": "square_10in", "track_mm": 202.0, "mechanism_id": str(mech_check["mech"])})
		robot.rebuild_from_config(cfg_bf, Vector3(19.479, 39.0, 0.0), arena.get_arena_surface_y())
		var bf_sig_t1 := _snapshot_colliders(robot)
		var bf_parts := robot.get_part_nodes()
		var pkey := str(mech_check["part"])
		t.assert_true(bf_parts.has(pkey), "%s registers part '%s'" % [mech_check["mech"], pkey])
		if bf_parts.has(pkey):
			var pnode := bf_parts[pkey] as Node3D
			t.assert_eq(str(pnode.get_meta("asset_id", "")), str(mech_check["asset"]), "%s uses dedicated Tier-1 asset '%s'" % [mech_check["mech"], mech_check["asset"]])
			t.assert_eq(str(pnode.get_meta("visual_tier", "")), "tier1", "%s starts in tier1" % mech_check["mech"])
		robot.set_visual_tier("tier0")
		t.assert_eq(_snapshot_colliders(robot), bf_sig_t1, "%s Jolt colliders invariant in tier0" % mech_check["mech"])
		robot.set_visual_tier("tier1")
		t.assert_eq(_snapshot_colliders(robot), bf_sig_t1, "%s Jolt colliders invariant after tier1 restore" % mech_check["mech"])

	t.tree.root.remove_child(robot)
	robot.free()
	t.tree.root.remove_child(arena)
	arena.free()

	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "tier1 <-> tier0 toggle leaks zero orphan nodes")


func _snapshot_colliders(root_node: Node) -> Array[String]:
	var rows: Array[String] = []
	var stack: Array[Node] = [root_node]
	while not stack.is_empty():
		var cur: Node = stack.pop_back()
		if cur is CollisionShape3D:
			var cs := cur as CollisionShape3D
			var pname := str(cs.get_parent().name) if cs.get_parent() != null else ""
			var sh := cs.shape
			var sh_sig := "null"
			if sh is BoxShape3D:
				var sz := (sh as BoxShape3D).size
				sh_sig = "Box(%.5f,%.5f,%.5f)" % [sz.x, sz.y, sz.z]
			elif sh is SphereShape3D:
				sh_sig = "Sphere(%.5f)" % (sh as SphereShape3D).radius
			elif sh is CylinderShape3D:
				var cy := sh as CylinderShape3D
				sh_sig = "Cyl(%.5f,%.5f)" % [cy.radius, cy.height]
			elif sh != null:
				sh_sig = sh.get_class()
			var p := cs.position
			rows.append("%s|%s|%.5f,%.5f,%.5f|%s" % [pname, sh_sig, p.x, p.y, p.z, str(cs.disabled)])
		for ch in cur.get_children():
			stack.append(ch)
	rows.sort()
	return rows


func _find_lod_mesh(root: Node, lod_name: String) -> MeshInstance3D:
	var stack: Array[Node] = [root]
	while not stack.is_empty():
		var cur: Node = stack.pop_back()
		if cur is MeshInstance3D and (cur.name == lod_name or str(cur.name).begins_with(lod_name)):
			return cur as MeshInstance3D
		for ch in cur.get_children():
			stack.append(ch)
	return null


func _count_physics_nodes(root: Node) -> int:
	var count := 0
	var stack: Array[Node] = [root]
	while not stack.is_empty():
		var cur: Node = stack.pop_back()
		if cur is CollisionShape3D or cur is CollisionPolygon3D or cur is PhysicsBody3D or cur is Area3D:
			count += 1
		for ch in cur.get_children():
			stack.append(ch)
	return count


func _transformed_aabb(root_3d: Node3D, mi: MeshInstance3D) -> AABB:
	var xf := Transform3D.IDENTITY
	var cur: Node = mi
	while cur != null and cur != root_3d:
		if cur is Node3D:
			xf = (cur as Node3D).transform * xf
		cur = cur.get_parent()
	var local_aabb := mi.mesh.get_aabb()
	var corners: Array[Vector3] = []
	for ix in [0.0, 1.0]:
		for iy in [0.0, 1.0]:
			for iz in [0.0, 1.0]:
				var c := local_aabb.position + Vector3(local_aabb.size.x * ix, local_aabb.size.y * iy, local_aabb.size.z * iz)
				corners.append(xf * c)
	var min_p := corners[0]
	var max_p := corners[0]
	for p in corners:
		min_p = min_p.min(p)
		max_p = max_p.max(p)
	return AABB(min_p, max_p - min_p)


func _primary_surface_albedo_color(mi: MeshInstance3D) -> Color:
	if mi == null or mi.mesh == null:
		return Color.BLACK
	var best_col := Color.BLACK
	var best_diff := -1.0
	for s_idx in range(mi.mesh.get_surface_count()):
		var mat := mi.get_active_material(s_idx) as StandardMaterial3D
		if mat != null:
			var d := maxf(absf(mat.albedo_color.r - mat.albedo_color.b), absf(mat.albedo_color.r - mat.albedo_color.g))
			if d > best_diff:
				best_diff = d
				best_col = mat.albedo_color
	return best_col


func _is_hex_sha256(s: String) -> bool:
	if s.length() != 64:
		return false
	for i in range(64):
		var c := s.unicode_at(i)
		var is_digit := c >= 48 and c <= 57
		var is_hex_lower := c >= 97 and c <= 102
		if not (is_digit or is_hex_lower):
			return false
	return true


func _sha256_bytes(data: PackedByteArray) -> String:
	var ctx := HashingContext.new()
	ctx.start(HashingContext.HASH_SHA256)
	ctx.update(data)
	return ctx.finish().hex_encode()
