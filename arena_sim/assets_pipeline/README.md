# `arena_sim/assets_pipeline/` — 100% Open-Source Headless Blender PBR Pipeline

Reproducible, zero-vendor-CAD procedural 3D PBR asset pipeline for `arena_sim` built with headless **Blender 4.0.2** (`bpy`, `bmesh`, `mathutils.bvhtree`, `io_scene_gltf2`) and **Godot 4.7.2-stable**.

> **Personal Hobby & AI-Assisted Framing:** Developed as a personal hobby and learning simulation pipeline with AI-assisted authoring and agent-run build/verification checks. Every `.glb` model and AprilTag texture is authored 100% procedurally in open-source Python/Blender `bmesh` directly from `arena_sim/project/data/arena-catalog.json` dimensions and published Pololu `#4754` hardware specs — **zero vendor STEP/STL/F3D/CAD imports**.

## Generated Assets (26 Tier-1 PBR `.glb` Modules + 3 AprilTag Textures)

1. `workshop_table_4x8` — 4×8 ft (`2.4384 × 0.0254 × 1.2192 m`) phenolic-topped birch plywood arena deck with brushed aluminum C-channel perimeter apron, corner gussets, and under-deck stringers.
2. `robot_chassis_square10` — 10×10 in (`0.254 × 0.008 × 0.254 m`) U-notched carbon/aluminum chassis plate with open front tire intake bay and brass M3 standoff collars.
3. `robot_chassis_round10` — 10 in (`0.254 × 0.008 × 0.254 m`) notched circular competition deck with open front tire bay, anodized rim, and brass standoffs.
4. `motor_37d70l_16mm` — Published Pololu `#4754` `37D × 70L mm` brushed gearmotor + rear `64 CPR` encoder cap/PCB + `6 × 16 mm` D-shaft (`0.037 × 0.086 × 0.037 m`).
5. `wheel_60mm` — 60×14 mm high-grip 5-spoke competition wheel with recessed tread blocks.
6. `wheel_80mm` — 80×13.5 mm rubber 6-spoke wheel with center tread rib and steel hub screws.
7. `wheel_90mm` — 90×22 mm wide chevron-lugged 8-spoke traction wheel with brass center collar.
8. `ball_caster` — 24 mm chrome steel bearing ball, stamped stainless shroud, and flanged top mount.
9. `lift_mast_assembly` — Dual-rail extruded aluminum vertical lift mast with stainless leadscrew, brass acme nut, and lower servo housing.
10. `fork_and_gate_54mm` — Open-bay dual lifting tines (`±11 mm` spacing clearing `52 mm` pit rails), rear backstop, flared amber guides, and `54 mm` gate slide rods.
11. `roller_scoop_intake` — Cheek-framed scoop cradle with compliant emerald star-paddle roller intake bar.
12. `sensor_bar_tof_cam` — Teal PCB carrier bar with 5 angled ToF optical modules (`0°`, `±20°`, `±32°`), central camera barrel, and aluminum shroud.
13. `plush_vehicle_guide` — `8.55 × 5.5 × 8.2 in` sculpted plush stock-car silhouette with cab windows, racing stripe, spoiler, headlights, and four plush wheels.
14. `plush_vehicle_small` — `8.0 × 4.0 × 4.0 in` narrow sleek toy racer silhouette.
15. `human_safety_disc` — 10 in diameter × 0.5 in high-visibility red/yellow/white concentric safety floor disc.
16. `spare_tire_elastomer` — `68.18 mm` OD × `27.60 mm` thick (`40.30 mm` bore) revolved elastomer tire using tintable `PBR_tint_elastomer` (`RedSpareTire` vs `BlueSpareTire`).
17. `pit_rail_fixture` — `110 × 14 × 6 mm` machined steel pit guide rail with tapered `±X` entry ramps and mounting bolts.
18. `apriltag_flag_post` — `75 × 75 × 12 mm` framed signboard embedding procedural high-contrast `tagStandard41h12` ID 1 (front `-X`) and ID 2 (rear `+X`), alongside generated `apriltag_41h12_id{1,2,3}.png` textures.
19. `electronics_pack` — Sculpted Pico 2 MCU, dual motor driver, strapped 12 V LiPo, XT60/wire looms, and red E-stop mushroom.
20. `chassis_risers` — Machined hex aluminum standoffs, slotted upper rails, and stainless fasteners.
21. `wheel_hub` — Anodized 6-bolt aluminum wheel mounting hub with 6 mm shaft clamping boss.
22. `camera_module` — Forward-facing (`+X`) AprilTag/flag vision camera with M12 lens barrel, PCB, and status LED.
23. `flag_servo` — Micro-servo actuator housing with mounting ears, brass output spline, and horn for the victory flag.
24. `gate_54mm_bar` — Anodized crimson `54 mm` prismatic tire-retention gate with compliant foam bumper and linear bushings.
25. `beveled_wedge_scoop` — Bare-floor `10°` tapered spring-steel beveled-wedge scoop, rear tire pocket cradle, anodized side cheeks, and backstop.
26. `bore_mandrel_assembly` — Bare-floor inverted overhead cantilever arm, `Ø60 mm` alignment collar, tapered `Ø34 mm` mandrel pin with chamfered tip, and 3 symmetric `120°` radial shoe guide pockets.

## Technical Guarantees

- **Bottom-Center Metric Normalization:** Every `.glb` rests flush at `min_y == 0.0` (Godot Y-up) and centered around `X = 0, Z = 0`.
- **Baked Vertex AO (`COLOR_0`):** Deterministic 16-ray Fibonacci-hemisphere `BVHTree` raycast + floor-contact gradient (`0.55..1.0` grayscale) baked into glTF `COLOR_0` on 100% of surfaces across all 3 LODs for WebGL 2 & Vulkan parity.
- **3-Tier Explicit LODs:** `LOD0_High`, `LOD1_Medium`, `LOD2_Low` with strictly monotonic triangle counts (`lod0 > lod1 > lod2 > 0`), bound by `AssetLibrary` to Godot `visibility_range_begin` / `visibility_range_end` (`[0, 10, 22] m`).
- **Strict Size Cap:** Combined byte size of all 26 `.glb` files is strictly `< 5 MB` (`< 5,242,880` bytes).
- **Manifest Integrity:** `arena_sim/project/data/assets-manifest.json` (`schema: "arena-sim/assets-manifest/1"`) records exact SHA-256 checksums, byte sizes, LOD triangle counts, metric bounds, provenance, and zero host filesystem paths.

## Commands

```bash
# Rebuild all 26 Tier-1 .glb assets + procedural AprilTag textures + assets-manifest.json
bash arena_sim/tools/build_tier1_assets.sh

# Rebuild a subset via headless Blender
blender --background --factory-startup --python-exit-code 1 \
  --python arena_sim/assets_pipeline/build_assets.py -- \
  --only wheel_80mm,motor_37d70l_16mm

# Re-import into Godot 4.7.2 and run all GDScript test suites
GODOT_BIN="$(bash arena_sim/tools/install_godot.sh --print-bin)"
"$GODOT_BIN" --headless --path ./arena_sim/project --import --quit
"$GODOT_BIN" --headless --path ./arena_sim/project --script res://tests/run_tests.gd
```

## Upstream Open-Source Credits

- **Blender 4.0.2** (`bpy`, `bmesh`, `mathutils.bvhtree`, `io_scene_gltf2`) — headless mesh modeling, AO raycast baking, and glTF 2.0 `.glb` export.
- **Godot Engine 4.7.2-stable** — glTF 2.0 runtime scene loading, `visibility_range` LOD switching, and `forward_plus` / `gl_compatibility` rendering.
- **AprilTag 3 (`tagStandard41h12`)** — open-source visual fiducial family (`IDs 1–3`).
