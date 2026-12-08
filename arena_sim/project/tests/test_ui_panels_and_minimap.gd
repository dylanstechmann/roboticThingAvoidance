extends RefCounted


func _test_deck_blueprint_3view_and_hud_assembly_tab(t: TestHarness) -> void:
	var catalog := ArenaCatalog.load_default()
	var cfg := RobotConfig.default_config(catalog)
	var bp := DeckBlueprintPanel.new()
	bp.custom_minimum_size = Vector2(340.0, 268.0)
	bp.size = Vector2(340.0, 268.0)
	t.tree.root.add_child(bp)
	bp.update_from_config(cfg)
	await t.tree.process_frame

	var sum_top := bp.get_blueprint_summary()
	t.assert_eq(str(sum_top.get("view_mode", "")), "top", "DeckBlueprintPanel defaults to top X-Y view")
	var st: Dictionary = sum_top.get("stackup_checks", {}) as Dictionary
	t.assert_near(float(st.get("wheel_axle_mm", 0.0)), 40.0, 0.05, "Wheel axle height is 40.0 mm")
	t.assert_near(float(st.get("deck_top_mm", 0.0)), 28.6, 0.05, "Deck top height is 28.6 mm")
	t.assert_near(float(st.get("deck_bottom_mm", 0.0)), 23.6, 0.05, "Under-deck bottom is 23.6 mm")
	t.assert_near(float(st.get("caster_riser_mm", 0.0)), 6.905, 0.02, "Rear caster riser stack is 6.905 mm")
	t.assert_near(float(st.get("divider_1x1_clearance_mm", 0.0)), -1.8, 0.05, "1x1 divider straddle clearance is -1.8 mm")
	t.assert_near(float(st.get("divider_1x2_clearance_mm", 0.0)), -14.5, 0.05, "1x2 divider straddle clearance is -14.5 mm")
	t.assert_true(bool(st.get("straddle_rub_warning", false)), "Default 80 mm wheel deck triggers straddle-rub warning vs 25.4 mm divider")
	t.assert_near(float(st.get("pit_rail_clearance_mm", 0.0)), 4.0, 0.05, "14 mm pit rail vs 18 mm front skirt clearance is +4.0 mm")
	t.assert_true(bool(st.get("motor_hub_conflict", false)), "16 mm D-shaft vs 21.1 mm hub offset flags engagement conflict (vs 22 mm STEP)")
	t.assert_near(float(st.get("shaft_engagement_margin_mm", 0.0)), -5.1, 0.05, "D-shaft hub engagement margin is -5.1 mm")
	t.assert_gt(float(st.get("tip_angle_front_deg", 0.0)), 45.0, "Braking CoM tipping cone front angle computed")
	t.assert_near(float(st.get("envelope_10in_mm", 0.0)), 254.0, 0.01, "10.0 in envelope is 254.0 mm")
	t.assert_near(float(st.get("envelope_12in_mm", 0.0)), 304.8, 0.01, "12.0 in envelope is 304.8 mm")

	# Bare-floor (0 mm rail) increases pit rail clearance to +18.0 mm
	bp.set_blueprint_options({"pit_rail_height_mm": 0.0})
	var sum_bare := bp.get_blueprint_summary()
	t.assert_near(float((sum_bare.get("stackup_checks", {}) as Dictionary).get("pit_rail_clearance_mm", 0.0)), 18.0, 0.05, "0 mm bare floor gives +18.0 mm front skirt clearance")
	bp.set_blueprint_options({"pit_rail_height_mm": 14.0})

	# Switch to Side X-Z and interactively measure vertical floor -> wheel axle (40.0 mm)
	var sum_side := bp.set_view_mode("side")
	t.assert_eq(str(sum_side.get("view_mode", "")), "side", "set_view_mode('side') switches to Side Elevation X-Z")
	bp.set_blueprint_options({"measure_mode": true, "show_sizing_box": true})
	bp.queue_redraw()
	await t.tree.process_frame

	var floor_px := bp.get_section_anchor_local_position("floor_datum")
	var axle_px := bp.get_section_anchor_local_position("wheel_axle")
	t.assert_gt(floor_px.x, 0.0, "Side view floor_datum anchor has valid local position")
	t.assert_gt(axle_px.x, 0.0, "Side view wheel_axle anchor has valid local position")
	var ev_a := InputEventMouseButton.new()
	ev_a.button_index = MOUSE_BUTTON_LEFT
	ev_a.pressed = true
	ev_a.position = floor_px
	bp._gui_input(ev_a)
	var ev_b := InputEventMouseButton.new()
	ev_b.button_index = MOUSE_BUTTON_LEFT
	ev_b.pressed = true
	ev_b.position = axle_px
	bp._gui_input(ev_b)
	var meas_side := bp.get_measurement()
	t.assert_true(bool(meas_side.get("active", false)), "Side view click-to-measure activates measurement")
	t.assert_near(float(meas_side.get("dz_mm", 0.0)), 40.0, 0.5, "Side view floor-to-axle vertical measurement is 40.0 mm")

	# Switch to Axle Y-Z and measure deck_bottom vs divider_1x1
	var sum_axle := bp.set_view_mode("axle")
	t.assert_eq(str(sum_axle.get("view_mode", "")), "axle", "set_view_mode('axle') switches to Axle Section Y-Z")
	bp.queue_redraw()
	await t.tree.process_frame
	var hub_px := bp.get_section_anchor_local_position("hub_face")
	var tip_px := bp.get_section_anchor_local_position("dshaft_tip")
	t.assert_gt(hub_px.x, 0.0, "Axle view hub_face anchor resolves")
	t.assert_gt(tip_px.x, 0.0, "Axle view dshaft_tip anchor resolves")
	bp.set_view_mode("top")

	# HudAssemblyTab HFlowContainer narrow portrait width (zero horizontal overflow)
	var host := VBoxContainer.new()
	host.custom_minimum_size = Vector2(360.0, 640.0)
	host.size = Vector2(360.0, 640.0)
	t.tree.root.add_child(host)
	var refs: Dictionary = {}
	var tab := HudAssemblyTab.new()
	tab.build(host, refs, func(_m: String, _a: Array = []) -> Variant: return {})
	var page := (refs.get("drawer_pages", {}) as Dictionary).get("assembly", null) as Control
	if page != null:
		page.visible = true
	await t.tree.process_frame
	await t.tree.process_frame

	var view_bar := host.find_child("DeckBlueprintViewBar", true, false) as HFlowContainer
	var tb_bar := host.find_child("DeckBlueprintToolbar", true, false) as HFlowContainer
	var btn_side := host.find_child("BlueprintViewSideBtn", true, false) as Button
	var btn_axle := host.find_child("BlueprintViewAxleBtn", true, false) as Button
	var tab_bp := refs.get("deck_blueprint_panel") as DeckBlueprintPanel
	t.assert_not_null(view_bar, "HudAssemblyTab mounts DeckBlueprintViewBar as HFlowContainer")
	t.assert_not_null(tb_bar, "HudAssemblyTab mounts DeckBlueprintToolbar as HFlowContainer")
	t.assert_not_null(btn_side, "BlueprintViewSideBtn present")
	t.assert_not_null(btn_axle, "BlueprintViewAxleBtn present")
	if view_bar != null and tab_bp != null:
		t.assert_true(view_bar.size.x <= 361.0, "DeckBlueprintViewBar fits narrow 360px drawer without overflow (w=%.1f)" % view_bar.size.x)
		t.assert_true(tab_bp.size.x <= 361.0, "DeckBlueprintPanel fits narrow 360px drawer without overflow (w=%.1f)" % tab_bp.size.x)
		btn_side.pressed.emit()
		t.assert_eq(tab_bp.get_view_mode(), "side", "Clicking Side X-Z tab switches DeckBlueprintPanel to side view")
		btn_axle.pressed.emit()
		t.assert_eq(tab_bp.get_view_mode(), "axle", "Clicking Axle Y-Z tab switches DeckBlueprintPanel to axle view")

	t.tree.root.remove_child(host)
	host.free()
	t.tree.root.remove_child(bp)
	bp.free()


func _test_tactical_minimap_geometry_and_camera_focus(t: TestHarness) -> void:
	var mm := TacticalMinimapPanel.new()
	mm.custom_minimum_size = Vector2(320.0, 168.0)
	mm.size = Vector2(320.0, 168.0)
	t.tree.root.add_child(mm)
	await t.tree.process_frame

	t.assert_eq(mm.mouse_filter, Control.MOUSE_FILTER_STOP, "Visible TacticalMinimapPanel uses MOUSE_FILTER_STOP")
	mm.visible = false
	t.assert_eq(mm.mouse_filter, Control.MOUSE_FILTER_PASS, "Hidden TacticalMinimapPanel uses MOUSE_FILTER_PASS")
	mm.visible = true
	t.assert_eq(mm.mouse_filter, Control.MOUSE_FILTER_STOP, "Re-shown TacticalMinimapPanel restores MOUSE_FILTER_STOP")

	# Canonical CAD fallback geometry (4 bug fixes)
	var geom := mm.get_resolved_geometry()
	var cb: Dictionary = geom["checker_band"]
	t.assert_near(float(cb["x0"]), 25.0, 0.01, "Checker band x0 == 25.0 (not 34)")
	t.assert_near(float(cb["x1"]), 29.0, 0.01, "Checker band x1 == 29.0")
	t.assert_near(float((cb["low_y"] as Array)[0]), 1.0, 0.01, "Checker south band y0 == 1.0")
	t.assert_near(float((cb["low_y"] as Array)[1]), 16.0, 0.01, "Checker south band y1 == 16.0")
	t.assert_near(float((cb["high_y"] as Array)[0]), 32.0, 0.01, "Checker north band y0 == 32.0")
	t.assert_near(float((cb["high_y"] as Array)[1]), 47.0, 0.01, "Checker north band y1 == 47.0")

	var pboxes: Array = geom["pit_boxes"]
	t.assert_eq(pboxes.size(), 3, "3 canonical pit boxes resolved")
	t.assert_near(float((pboxes[0] as Dictionary)["y0"]), 3.0, 0.01, "Pit box 1 y0 == 3.0")
	t.assert_near(float((pboxes[0] as Dictionary)["y1"]), 15.0, 0.01, "Pit box 1 y1 == 15.0")
	t.assert_near(float((pboxes[1] as Dictionary)["y0"]), 18.0, 0.01, "Pit box 2 y0 == 18.0")
	t.assert_near(float((pboxes[1] as Dictionary)["y1"]), 30.0, 0.01, "Pit box 2 y1 == 30.0")
	t.assert_near(float((pboxes[2] as Dictionary)["y0"]), 33.0, 0.01, "Pit box 3 y0 == 33.0")
	t.assert_near(float((pboxes[2] as Dictionary)["y1"]), 45.0, 0.01, "Pit box 3 y1 == 45.0")

	var sb: Dictionary = geom["start_box"]
	t.assert_near(float(sb["x0"]), 13.479, 0.01, "Start box x0 == 13.479")
	t.assert_near(float(sb["x1"]), 25.479, 0.01, "Start box x1 == 25.479")
	t.assert_near(float(sb["y0"]), 33.0, 0.01, "Start box y0 == 33.0")
	t.assert_near(float(sb["y1"]), 45.0, 0.01, "Start box y1 == 45.0")

	var pd: Dictionary = geom["pit_divider"]
	t.assert_near(float(pd["x0"]), 26.479, 0.01, "Pit divider x0 == 26.479")
	t.assert_near(float(pd["x1"]), 27.999, 0.01, "Pit divider x1 == 27.999")
	t.assert_near(float(pd["y0"]), 16.026, 0.01, "Pit divider y0 == 16.026")
	t.assert_near(float(pd["y1"]), 31.979, 0.01, "Pit divider y1 == 31.979")

	# Click-to-focus signal + CameraRig.focus_arena_point()
	var rig := CameraRig.new()
	t.tree.root.add_child(rig)
	rig.set_mode("chase")
	var clicked_pts: Array[Vector2] = []
	mm.minimap_clicked.connect(func(pt_in: Vector2) -> void:
		clicked_pts.append(pt_in)
		rig.focus_arena_point(pt_in, true)
	)
	mm.queue_redraw()
	await t.tree.process_frame
	var target_in := Vector2(62.0, 14.0)
	var click_px := mm.arena_to_local_px(target_in)
	var ev_click := InputEventMouseButton.new()
	ev_click.button_index = MOUSE_BUTTON_LEFT
	ev_click.pressed = true
	ev_click.position = click_px
	mm._gui_input(ev_click)

	t.assert_eq(clicked_pts.size(), 1, "Clicking minimap emits minimap_clicked signal")
	if not clicked_pts.is_empty():
		t.assert_near(clicked_pts[0].x, target_in.x, 0.6, "minimap_clicked X matches arena coordinate")
		t.assert_near(clicked_pts[0].y, target_in.y, 0.6, "minimap_clicked Y matches arena coordinate")
	t.assert_eq(rig.get_mode(), "orbit", "CameraRig.focus_arena_point switches to orbit mode cleanly")
	var exp_world := ArenaBuilder.arena_in_to_world(target_in.x, target_in.y, 2.0, ArenaBuilder.ARENA_SURFACE_Y)
	t.assert_near(rig.get_orbit_target_goal().x, exp_world.x, 0.02, "Orbit target X matches focused arena point")
	t.assert_near(rig.get_orbit_target_goal().z, exp_world.z, 0.02, "Orbit target Z matches focused arena point")
	var bad_focus := rig.focus_arena_point(Vector2(NAN, 10.0))
	t.assert_false(bool(bad_focus.get("ok", true)), "CameraRig.focus_arena_point rejects non-finite coordinates")

	t.tree.root.remove_child(rig)
	rig.free()
	t.tree.root.remove_child(mm)
	mm.free()


func _test_rl_inspector_mlp_jacobian_and_linear(t: TestHarness) -> void:
	var panel := RlInspectorPanel.new()
	panel.custom_minimum_size = Vector2(280.0, 168.0)
	panel.size = Vector2(280.0, 168.0)
	t.tree.root.add_child(panel)

	var labels := ["dx", "dy", "hdg", "cos", "sin", "v", "w", "t0", "t1", "t2", "t3", "t4", "l0", "l1", "l2", "l3", "pit", "lap"]
	var obs: Array[float] = []
	for i in range(18):
		obs.append(0.2 * sin(float(i) + 0.3))

	panel.update_inspection({
		"is_rl_active": true,
		"policy_id": "test_mlp_v2",
		"arch": "mlp",
		"hidden_dim": 4,
		"labels": labels,
		"obs": obs,
		"hidden_activations": [0.64, -0.48, 0.19, -0.82],
		"v_cmd": 0.72,
		"w_cmd": -0.31,
		"top_v_contrib": [
			{"idx": 8, "label": "t1", "contrib": 0.34},
			{"idx": 2, "label": "hdg", "contrib": -0.21},
			{"idx": 5, "label": "v", "contrib": 0.14},
		],
		"top_w_contrib": [
			{"idx": 2, "label": "hdg", "contrib": -0.49},
			{"idx": 7, "label": "t0", "contrib": 0.22},
			{"idx": 11, "label": "t4", "contrib": -0.11},
		],
	})
	await t.tree.process_frame
	var mlp_sum := panel.get_attribution_summary()
	t.assert_eq(str(mlp_sum.get("arch", "")), "mlp", "RlInspectorPanel reports mlp arch")
	t.assert_true(bool(mlp_sum.get("has_hidden_strip", false)), "RlInspectorPanel enables hidden tanh strip for MLP")
	t.assert_eq(int(mlp_sum.get("hidden_count", 0)), 4, "RlInspectorPanel tracks 4 hidden tanh neurons")
	t.assert_true(bool(mlp_sum.get("has_jacobian", false)), "RlInspectorPanel enables Jacobian attribution for MLP")
	t.assert_eq(int(mlp_sum.get("top_v_count", 0)), 3, "RlInspectorPanel formats top-3 v Jacobian drivers")
	t.assert_eq(int(mlp_sum.get("top_w_count", 0)), 3, "RlInspectorPanel formats top-3 w Jacobian drivers")
	t.assert_contains(str(mlp_sum.get("top_v_text", "")), "t1", "MLP top_v_text includes 1st contributor")
	t.assert_contains(str(mlp_sum.get("top_v_text", "")), "v:", "MLP top_v_text includes v: prefix")
	t.assert_contains(str(mlp_sum.get("top_w_text", "")), "t4", "MLP top_w_text includes 3rd contributor")

	# Linear rl-policy/1 remains preserved
	panel.update_inspection({
		"is_rl_active": true,
		"policy_id": "rl_v3_primary",
		"arch": "linear",
		"labels": labels,
		"obs": obs,
		"v_cmd": 0.80,
		"w_cmd": 0.15,
		"top_v_contrib": [{"idx": 0, "label": "dx", "contrib": 0.45}, {"idx": 8, "label": "t1", "contrib": 0.20}],
		"top_w_contrib": [{"idx": 2, "label": "hdg", "contrib": -0.50}, {"idx": 7, "label": "t0", "contrib": 0.18}],
	})
	await t.tree.process_frame
	var lin_sum := panel.get_attribution_summary()
	t.assert_eq(str(lin_sum.get("arch", "")), "linear", "RlInspectorPanel preserves linear view")
	t.assert_false(bool(lin_sum.get("has_hidden_strip", true)), "Linear mode omits hidden tanh strip")

	t.tree.root.remove_child(panel)
	panel.free()


func _test_quality_manager_gpu_vs_software_clamp(t: TestHarness) -> void:
	var qm := QualityManager.new()
	t.assert_eq(qm.get_current_preset(), "medium", "QualityManager boot default preset remains medium")
	t.assert_eq(qm.detect_default_preset(), "medium", "Headless default preset stays medium")

	var hw_cfg := qm.apply_preset("high", null, null, null, "NVIDIA GeForce RTX 4070")
	t.assert_eq(int(hw_cfg.get("msaa_3d", -1)), int(Viewport.MSAA_4X), "Hardware GPU high tier enables MSAA_4X")
	t.assert_eq(int(hw_cfg.get("shadow_atlas_size", 0)), 4096, "Hardware GPU high tier enables 4096 shadow atlas")
	t.assert_true(bool(hw_cfg.get("glow_enabled", false)), "Hardware GPU high tier enables glow")
	t.assert_false(bool(hw_cfg.get("software_rasterizer_clamped", true)), "Hardware GPU does not trigger software clamp")

	for sw_name in [
		"Google SwiftShader",
		"ANGLE (Google, Vulkan 1.3.0 (SwiftShader Device (Subzero) (0x0000C0DE)), SwiftShader driver)",
		"llvmpipe (LLVM 15.0.7, 256 bits)",
	]:
		var sw_cfg := qm.apply_preset("high", null, null, null, sw_name)
		t.assert_eq(int(sw_cfg.get("msaa_3d", -1)), int(Viewport.MSAA_2X), "Software rasterizer (%s) clamps high tier to MSAA_2X" % sw_name)
		t.assert_eq(int(sw_cfg.get("shadow_atlas_size", 0)), 2048, "Software rasterizer (%s) clamps high tier shadows to 2048" % sw_name)
		t.assert_true(bool(sw_cfg.get("software_rasterizer_clamped", false)), "Software rasterizer flag set for %s" % sw_name)

	qm.free()


func _test_sensor_overlay_revision_caching(t: TestHarness) -> void:
	var base_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	var catalog := ArenaCatalog.load_default()
	var world := RulesetWorld.build(catalog, "world-ccw-line-sq-adv-align", "cad_1x1", 1.0, 100)
	var overlay := SensorOverlay3D.new()
	t.tree.root.add_child(overlay)

	overlay.set_flags({
		"planned_path": true,
		"reference_ghost": true,
		"contact_heatmap": true,
	})

	var pts := PackedVector2Array([Vector2(20.0, 39.0), Vector2(40.0, 39.0), Vector2(70.0, 16.0)])
	var ghost_pts := PackedVector2Array([Vector2(20.0, 39.0), Vector2(36.0, 24.0), Vector2(60.0, 12.0)])
	overlay.set_reference_ghost_trail(ghost_pts, Vector3(36.0, 24.0, 0.0), 4.25)
	overlay.set_batch_heatmap_points([{"x_in": 50.0, "y_in": 15.0, "kind": "wall"}])

	var rstate := {"pose_in": Vector3(20.0, 39.0, 0.0)}
	var mout := {"pose_in": Vector3(20.0, 39.0, 0.0), "planned_path_in": pts}

	overlay.update_overlays(rstate, mout, [], world, ArenaBuilder.ARENA_SURFACE_Y)
	var s1 := overlay.get_cache_stats()
	var rev1 := overlay.get_revision_counters()
	t.assert_eq(int((s1["rebuilds"] as Dictionary)["planned_path_ribbon"]), 1, "Initial planned_path ribbon builds once")
	t.assert_eq(int((s1["rebuilds"] as Dictionary)["reference_ghost_ribbon"]), 1, "Initial reference_ghost ribbon builds once")
	t.assert_eq(int((s1["rebuilds"] as Dictionary)["contact_heatmap"]), 1, "Initial contact_heatmap builds once")

	# Repeated frame with identical data hits cache without rebuilding meshes or bumping revisions
	overlay.update_overlays(rstate, mout, [], world, ArenaBuilder.ARENA_SURFACE_Y)
	overlay.update_overlays(rstate, mout, [], world, ArenaBuilder.ARENA_SURFACE_Y)
	var s2 := overlay.get_cache_stats()
	var rev2 := overlay.get_revision_counters()
	t.assert_eq(int(rev2["path_rev"]), int(rev1["path_rev"]), "Unchanged planned_path preserves _path_rev")
	t.assert_eq(int(rev2["ghost_rev"]), int(rev1["ghost_rev"]), "Unchanged reference_ghost preserves _ghost_rev")
	t.assert_eq(int(rev2["heatmap_rev"]), int(rev1["heatmap_rev"]), "Unchanged heatmap preserves _heatmap_rev")
	t.assert_eq(int((s2["rebuilds"] as Dictionary)["planned_path_ribbon"]), 1, "Unchanged path skips ribbon rebuild")
	t.assert_eq(int((s2["rebuilds"] as Dictionary)["planned_path_mesh"]), 1, "Unchanged path+pose skips ImmediateMesh upload")
	t.assert_eq(int((s2["rebuilds"] as Dictionary)["reference_ghost_mesh"]), 1, "Unchanged ghost skips ImmediateMesh upload")
	t.assert_eq(int((s2["rebuilds"] as Dictionary)["contact_heatmap"]), 1, "Unchanged heatmap skips ImmediateMesh upload")
	t.assert_true(int((s2["cache_hits"] as Dictionary)["planned_path_mesh"]) >= 2, "Repeated path frames record cache hits")
	t.assert_true(int((s2["cache_hits"] as Dictionary)["contact_heatmap"]) >= 2, "Repeated heatmap frames record cache hits")

	# Dynamic robot pose moves lookahead ONLY -> ribbon stays cached while mesh updates
	var rstate_moved := {"pose_in": Vector3(28.0, 39.0, 0.0)}
	var mout_moved := {"pose_in": Vector3(28.0, 39.0, 0.0), "planned_path_in": pts}
	overlay.update_overlays(rstate_moved, mout_moved, [], world, ArenaBuilder.ARENA_SURFACE_Y)
	var s3 := overlay.get_cache_stats()
	t.assert_eq(int((s3["rebuilds"] as Dictionary)["planned_path_ribbon"]), 1, "Robot motion does not rebuild planned_path ribbon")
	t.assert_eq(int((s3["rebuilds"] as Dictionary)["planned_path_mesh"]), 2, "Robot motion updates lookahead marker")

	# Mutate path, ghost, and heatmap -> revisions increment and layers rebuild cleanly
	mout_moved["planned_path_in"] = PackedVector2Array([Vector2(28.0, 39.0), Vector2(55.0, 12.0)])
	overlay.set_reference_ghost_trail(PackedVector2Array([Vector2(20.0, 39.0), Vector2(48.0, 14.0)]), Vector3(48.0, 14.0, 0.0), 4.25)
	overlay.set_batch_heatmap_points([{"x_in": 50.0, "y_in": 15.0, "kind": "wall"}, {"x_in": 60.0, "y_in": 18.0, "kind": "vehicle"}])
	overlay.update_overlays(rstate_moved, mout_moved, [], world, ArenaBuilder.ARENA_SURFACE_Y)
	var s4 := overlay.get_cache_stats()
	var rev4 := overlay.get_revision_counters()
	t.assert_gt(int(rev4["path_rev"]), int(rev2["path_rev"]), "New planned_path increments _path_rev")
	t.assert_gt(int(rev4["ghost_rev"]), int(rev2["ghost_rev"]), "New reference_ghost increments _ghost_rev")
	t.assert_gt(int(rev4["heatmap_rev"]), int(rev2["heatmap_rev"]), "New heatmap points increment _heatmap_rev")
	t.assert_eq(int((s4["rebuilds"] as Dictionary)["planned_path_ribbon"]), 2, "New planned_path rebuilds ribbon")
	t.assert_eq(int((s4["rebuilds"] as Dictionary)["reference_ghost_ribbon"]), 2, "New reference_ghost rebuilds ribbon")
	t.assert_eq(int((s4["rebuilds"] as Dictionary)["contact_heatmap"]), 2, "New heatmap points rebuild contact_heatmap")

	t.tree.root.remove_child(overlay)
	overlay.free()
	var end_orphans := Performance.get_monitor(Performance.OBJECT_ORPHAN_NODE_COUNT)
	t.assert_eq(int(end_orphans), int(base_orphans), "SensorOverlay3D revision cache test leaks zero orphan nodes")


func run(t: TestHarness) -> void:
	await _test_deck_blueprint_3view_and_hud_assembly_tab(t)
	await _test_tactical_minimap_geometry_and_camera_focus(t)
	await _test_rl_inspector_mlp_jacobian_and_linear(t)
	_test_quality_manager_gpu_vs_software_clamp(t)
	_test_sensor_overlay_revision_caching(t)
