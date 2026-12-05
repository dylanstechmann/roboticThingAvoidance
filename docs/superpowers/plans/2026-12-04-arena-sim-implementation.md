# `arena_sim` (Godot 4.7.2 + Jolt + Blender PBR + MuJoCo 4.1.0 WASM) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build `arena_sim/`, a 100% open-source interactive 3D IEEE SoutheastCon 2027 robotics simulator, modular robot configurator, exploded assembly guide, verified MuJoCo 4.1.0 soft-contact bench suite, and parametric RL training/replay loop exported to dual MT/ST WebAssembly (GitHub Pages) and native desktop Vulkan from one Godot 4.7.2 + Jolt codebase.

**Architecture:** All new files live cleanly under `arena_sim/` on a dedicated `arena-sim-godot` worktree branched from `ai-orchestration` `HEAD` (`b29f20a`), keeping `origin/main` untouched as a revert baseline and preserving all 49 existing steps of `node tools/check-all.js`. Pure render-free GDScript modules in `arena_sim/project/sim_core/` own synced repo data, modular part configuration, ruleset worlds, sensors, 4-state EKF, controllers, GM2 V3 scoring, Build Mode layout, and atomic saves, while Jolt `RigidBody3D` owns live 6-DOF arena physics, headless Blender 4.0.2 builds baked-AO 3-tier LOD `.glb` assets, and a self-hosted lazy `@mujoco/mujoco@4.1.0` WASM Web Worker executes three verified soft-contact focus benches.

**Tech Stack:** Godot 4.7.2-stable (MIT), Jolt Physics (MIT), GDScript, Python 3.12 via `uv`, Blender 4.0.2 (GPL), MuJoCo 4.1.0 & `@mujoco/mujoco@4.1.0` WASM (Apache-2.0), `coi-serviceworker.js` (MIT), Node 24 + Playwright Chromium, GitHub Actions + GitHub Pages.

**Spec:** [2026-12-04-arena-sim-godot-mujoco-design.md](../specs/2026-12-04-arena-sim-godot-mujoco-design.md)

## Global Constraints

- **Git & branch isolation:** Work inside an isolated git worktree on branch `arena-sim-godot` branched from `ai-orchestration` `HEAD` (`b29f20a`); never overwrite `origin/main`, never touch uncommitted Nov 16 edits in `/workspace/roboticThingAvoidance`, and never modify sealed/pinned files (`share/Showcase-v13.html`, `derived/*-vN/`, `VERIFIED-FACTS.md`, `RULES-AND-SOURCES.md`, `GEOMETRY-AND-CONCEPTS.md`, `STRATEGY-AND-ARCHITECTURE.md`, `RESOURCES-AND-BUDGET.md`, `CURRENT-RULES-2026-10-29.md`, `software/stockcar/`, `firmware/`, or root `tools/`).
- **100% open-source, zero vendor CAD:** Use only open-source tools and procedural/published dimensions (`docs/motor-dimensions-published.md`); never import vendor STEP/Fusion geometry into `arena_sim/`.
- **Pinned tool versions (`arena_sim/project/tools.lock.json`):** Godot `4.7.2-stable` (`cadd3204...`), export templates (`f298490b...`), `@mujoco/mujoco@4.1.0` WASM (`d312a6de...`), Blender `4.0.2`, Python `mujoco>=4.1,<5`.
- **Zero external runtime requests & lazy WASM:** Zero CDN calls; self-hosted `vendor/mujoco/` loaded strictly on demand (`window.__ARENA_SIM_MUJOCO__.workerStarted === false` at page boot); loopback-only (`127.0.0.1`, `localhost`, `[::1]`) optional desktop sidecar.
- **Honest physics, rules & provenance:** Jolt `RigidBody3D` is sole 3D physics authority; no pickup welds or silent force/speed clamping; GM2 V3 timing pinned to `BONUS_S = 165.0 s`, `AUTO_STOP_S = 178.0 s`, `180.0 s` hard cap; split physical tire scoring (`+25/+12` red drop, `+40/+20` blue pickup revoked on drop) plus timed parity (`8.0 s`, `+65`); experimental worlds (`enf-align`, `adv-small`) explicitly badged as placeholders; every UI/export carries honest digital-simulation framing (not physical robot qualification).
- **iOS Safari & weak-device safety:** Dual MT/ST export (`dist/web/mt/` with guarded `coi-serviceworker.js`; `dist/web/st/` immediate boot on iOS/iPadOS Safari with zero reload loops, adaptive touch HUD, `< 512 MB` mobile RAM, `assets/tier1/` `< 5 MB` total).
- **Legacy gate parity:** `node tools/check-all.js` (49/49 steps) and `tests/folder-breakdown.test.js` must pass with zero regressions and an unchanged working tree.

## Review Focus

1. **Invalid/extreme user parameters (`0`/negative geometry vs. unclamped forces):** Reject non-positive/NaN chassis, wheel, or motor dimensions cleanly in `RobotConfig` while allowing extreme valid MuJoCo commands (`0–30 N` lift, `0.05–1.2 m/s` plush impact) unclamped so honest stall/pinch/tip hazards fire without `NaN` poses. *(Pinned in Tasks 2 & 8)*
2. **Corrupt or hostile JSON imports (`arena-sim/save/1`, `robot-config/1`, `rl-policy/1`, sidecar URL):** Wrong weight length (`!= 38`), `NaN`/`Infinity` entries, unknown world/part IDs, or non-loopback sidecar URLs (`http://evil.example:8765`) must reject atomically with zero partial state mutation and zero outbound requests. *(Pinned in Tasks 2, 3, 8, 9 & 11)*
3. **Mid-mission live part swaps, world switches, and plush/exchange mode toggles:** Rebuilding the Jolt robot or arena while rigid bodies (tires, plush toys) are moving or colliding must free previous nodes cleanly and reset EKF, timers, contact logs, and tire-retention state with zero dangling nodes or phantom scores. *(Pinned in Tasks 4 & 6)*
4. **Blocked `sessionStorage`, iOS Safari Private Mode, or unavailable WebGL2:** `index.html` must never enter a COI reload loop when `sessionStorage` throws or COI fails, must boot `Web_ST` directly on iOS Safari with `workerStarted === false`, and must display a clear WebGL2 diagnostic instead of a blank canvas. *(Pinned in Tasks 10 & 11)*
5. **Sealed legacy tree & `folder-breakdown.test.js` immutability:** Running all `arena_sim` tests, asset checks, exports, and Playwright runs must leave all sealed legacy files untouched and keep `node tools/check-all.js` 49/49 green. *(Pinned in Tasks 1 & 11)*

---

## File Structure Overview

- `arena_sim/project/` — Godot 4.7.2 + Jolt project (`project.godot`, `export_presets.cfg`, `tools.lock.json`, `scenes/main.tscn`, `data/{arena-catalog,assets-manifest,soft-contact-benches}.json`, `assets/tier1/*.glb`, `sim_core/*.gd`, `scripts/*.gd`, `tests/{run_tests,test_harness,test_*}.gd`).
- `arena_sim/assets_pipeline/` — `build_assets.py` (Blender 4.0.2 headless PBR + baked vertex AO + 3-tier LOD builder) and `README.md`.
- `arena_sim/soft_contact/` — `benches/{tire_acquisition_bench,plush_obstacle_contact_bench,drivetrain_traction_curb_bench}/model.xml`, `verify_mjcf.py`, `mujoco_sidecar.py`, `README.md`.
- `arena_sim/web/` — `index.html`, `coi-serviceworker.js`, `mujoco-worker.js` (and gitignored `vendor/mujoco/`).
- `arena_sim/tools/` — `sync_repo_data.py`, `test_sync_repo_data.py`, `train_modular_rl.py`, `test_train_modular_rl.py`, `build_tier1_assets.sh`, `install_godot.sh`, `install_mujoco_wasm.sh`, `export_all.sh`, `verify_web.cjs`.
- `.github/workflows/arena-sim-ci-pages.yml` — Automated verification + GitHub Pages deploy on `arena-sim-godot`, `main`, and `workflow_dispatch`.
- `.gitignore` & `README.md` — Ignore generated Godot/dist/vendor caches; link live hosted simulator at top of `README.md` while keeping `share/Showcase-v13.html` intact.

---

### Task 1: Isolated Worktree, Godot 4.7.2 Project Scaffold & Read-Only Repo Data Sync

**Files:**
- Modify: `.gitignore`
- Create: `arena_sim/project/project.godot`, `arena_sim/project/export_presets.cfg`, `arena_sim/project/tools.lock.json`
- Create: `arena_sim/tools/install_godot.sh`, `arena_sim/tools/sync_repo_data.py`, `arena_sim/tools/test_sync_repo_data.py`
- Create: `arena_sim/project/data/arena-catalog.json`
- Create: `arena_sim/project/sim_core/arena_catalog.gd`
- Create: `arena_sim/project/tests/run_tests.gd`, `arena_sim/project/tests/test_harness.gd`, `arena_sim/project/tests/test_arena_catalog.gd`

**Interfaces:**
- Consumes: Read-only repo files `derived/organizer-cad-v10/field-v10.json`, `software/stockcar/{ruleset,obstacles,humans,sensors_camera,sensors_vehicle,lapmodel}.py`, `derived/rl-v2/trained-weights.json`, `derived/rl-v3/world-ccw-line-sq-adv-align/trained-weights.json`, `docs/motor-dimensions-published.md`.
- Produces:
  - `arena_sim/project/data/arena-catalog.json` (`schema: "arena-sim/catalog/1"`, keys: `provenance`, `source_hashes`, `field`, `worlds`, `obstacles`, `sensors`, `scoring`, `motor_published`, `policies`).
  - `ArenaCatalog.load_default() -> ArenaCatalog` and `ArenaCatalog.load_from_path(path: String) -> ArenaCatalog` with getters `get_field() -> Dictionary`, `get_world(world_id: String) -> Dictionary`, `list_world_ids() -> Array[String]`, `get_policy(policy_id: String) -> Dictionary`, `get_scoring() -> Dictionary`, `get_motor_published() -> Dictionary`, `get_catalog_sha256() -> String`.

- [ ] **Step 1: Create clean isolated git worktree `arena-sim-godot` from `b29f20a` and commit design spec & plan**
  Run:
  ```bash
  git -C /workspace/roboticThingAvoidance worktree add /workspace/checklist-worktrees/roboticThingAvoidance-arena-sim -b arena-sim-godot b29f20a
  ```
  Copy `docs/superpowers/specs/2026-12-04-arena-sim-godot-mujoco-design.md` and `docs/superpowers/plans/2026-12-04-arena-sim-implementation.md` into the worktree and verify `git -C /workspace/roboticThingAvoidance status -s` still shows only the original Nov 16 edits untouched (remove the untracked spec/plan duplicates from `/workspace/roboticThingAvoidance` once committed in the worktree).

- [ ] **Step 2: Write failing Python unit test `arena_sim/tools/test_sync_repo_data.py`**
  Assert that `sync_repo_data.build_catalog(repo_root)` produces:
  - `schema == "arena-sim/catalog/1"` with zero host absolute paths (`/workspace/`, `/home/vscode/`, `/Users/`) and zero vendor-CAD `.step`/`.f3d` geometry imports;
  - all 8 world IDs from `ruleset.py` with `experimental_placeholder == True` on exactly `world-ccw-line-sq-enf-align` and `world-ccw-line-sq-adv-small`;
  - `scoring.bonus_s == 165.0`, `scoring.auto_stop_s == 178.0`, `scoring.hard_cap_s == 180.0`, `scoring.exchange_s == 8.0`;
  - `policies["rl_v2"].weights` length `38` and `policies["rl_v3_primary"].weights` length `38`, matching SHA-256 of checked-out files;
  - `motor_published` matching Pololu `#4754` (`gearbox_d_mm == 37.0`, `gearbox_l_mm == 70.0`, `mass_g == 205.0`, `shaft_d_mm == 6.0`, `shaft_l_mm == 16.0`, `rated_v == 12.0`, `no_load_rpm == 150.0`, `stall_kg_cm == 27.0`, `output_cpr == 4480`);
  - deterministic byte-identical `--check --offline` round-trip.

- [ ] **Step 3: Run Python test to verify it fails**
  Run: `python3 -B -m unittest arena_sim/tools/test_sync_repo_data.py -v`
  Expected: FAIL (`ModuleNotFoundError: No module named 'sync_repo_data'`).

- [ ] **Step 4: Implement `arena_sim/tools/sync_repo_data.py` (`emit` / `--check --offline`) and emit `arena_sim/project/data/arena-catalog.json`**
  Import `software/stockcar` constants read-only (no writes outside `arena_sim/project/data/arena-catalog.json`), parse published specs from `docs/motor-dimensions-published.md`, attach SHA-256 input hashes and explicit provenance tags (`organizer_cad_june2026`, `published_spec_not_measured`, `open_qa_assumption`, `synthetic_rl_v2`, `synthetic_rl_v3`), and verify `--check --offline` passes.

- [ ] **Step 5: Scaffold Godot 4.7.2 + Jolt project, `tools.lock.json`, `install_godot.sh`, `.gitignore`, and headless test runner**
  Create `arena_sim/project/project.godot` (Godot 4.7, `3d/physics_engine="Jolt Physics"`, `forward_plus` desktop + `gl_compatibility` mobile/web, input actions for WASD/Arrows/Q/E/F/Space/C/V/B/P/1-4), `export_presets.cfg` (`Web_ST`, `Web_MT`, `Linux`, `Windows`, `macOS` exporting to `../dist/...`), `tools.lock.json` (matching the pinned SHA-256s for Godot 4.7.2-stable and `@mujoco/mujoco@4.1.0`), `arena_sim/tools/install_godot.sh` (reusing `~/.cache/godot/4.7.2-stable`), `arena_sim/project/tests/run_tests.gd`, and `test_harness.gd`. Update `.gitignore` to ignore `arena_sim/project/.godot/`, `arena_sim/dist/`, `arena_sim/web/vendor/`, and `.superpowers/`.

- [ ] **Step 6: Write failing GDScript test `arena_sim/project/tests/test_arena_catalog.gd` and implement `arena_sim/project/sim_core/arena_catalog.gd`**
  Test loading `res://data/arena-catalog.json`, verifying all 8 worlds, `165.0`/`178.0` scoring bounds, both 38-weight policies, and failure on missing/corrupt JSON path. Implement `ArenaCatalog` so headless Godot runner passes.

- [ ] **Step 7: Verify Python sync, Godot headless suite, and legacy `node tools/check-all.js` (Review Focus #5)**
  Run:
  ```bash
  python3 -B -m unittest arena_sim/tools/test_sync_repo_data.py -v
  python3 -B arena_sim/tools/sync_repo_data.py --check --offline
  GODOT_BIN="$(bash arena_sim/tools/install_godot.sh --check)"
  "$GODOT_BIN" --headless --path ./arena_sim/project --import --quit
  "$GODOT_BIN" --headless --path ./arena_sim/project --script res://tests/run_tests.gd
  node --test tests/folder-breakdown.test.js
  ```
  Expected: All PASS.

- [ ] **Step 8: Commit Task 1**
  Commit design spec, plan, `.gitignore`, scaffold, `sync_repo_data.py`, `arena-catalog.json`, `ArenaCatalog`, and test harness on branch `arena-sim-godot`.

---

### Task 2: Modular Robot Configurator Core, Engineering Gates & Ruleset Worlds (`sim_core`)

**Files:**
- Create: `arena_sim/project/sim_core/robot_config.gd`
- Create: `arena_sim/project/sim_core/ruleset_world.gd`
- Create: `arena_sim/project/sim_core/robot_dynamics.gd`
- Test: `arena_sim/project/tests/test_robot_config_and_worlds.gd`

**Interfaces:**
- Consumes: `ArenaCatalog` (Task 1).
- Produces:
  - `RobotConfig`: `static func default_config(catalog: ArenaCatalog) -> RobotConfig`, `apply_patch(patch: Dictionary) -> Dictionary` (atomic: returns `{ok: bool, error: String}` and leaves config untouched on invalid values), `evaluate_gates() -> Dictionary` (`sizing_box_pass`, `overall_width_in`, `overall_length_in`, `overall_height_in`, `motor_gap_mm`, `motor_gap_pass`, `total_mass_kg`, `com_local_m`, `max_wheel_speed_m_s`, `max_accel_m_s2`, `uturn_speed_limit_m_s`), `to_dict() -> Dictionary` (`schema: "robot-config/1"`), `static func from_dict(data: Dictionary, catalog: ArenaCatalog) -> Dictionary` (`{ok, config, error}`), `to_mujoco_params() -> Dictionary`.
  - `RulesetWorld`: `static func build(catalog: ArenaCatalog, world_id: String, divider_variant: String = "cad_1x1", wall_thickness_in: float = 1.0, seed: int = 100) -> RulesetWorld`, properties `world_id`, `experimental_placeholder`, `direction`, `lap_mode`, `body_shape`, `lane_rule`, `barriers_in`, `pit_boxes_in`, `start_box_in`, `checker_band_in`, `obstacles` (deterministic layout matching `stockcar/obstacles.py`), `assigned_box` (`1..3`), `corridor_y(side: String) -> Vector2`.
  - `RobotDynamics`: `static func wheel_commands_to_forces(cfg: RobotConfig, v_cmd_norm: float, w_cmd_norm: float, current_v_m_s: float, current_w_rad_s: float, surface_mu: float) -> Dictionary` (`left_force_n`, `right_force_n`, `bus_v`, `current_a`, `saturated`, `slip_ratio`, `forward_force_n`, `yaw_torque_nm`).

- [ ] **Step 1: Write failing test `arena_sim/project/tests/test_robot_config_and_worlds.gd`**
  Assert:
  - Default config (`square_10in`, `pololu_4754_70to1`, `80mm_rubber`, `190 mm` track, `fork_and_54mm_gate`, `tof_5ray_plus_cam`) satisfies 10 in sizing box (`overall_width_in <= 10.0`), reports honest motor-body gap (`track_mm - 2*hub_offset - 2*motor_l_mm`, failing the `8.0 mm` gate when `190 mm` track leaves `< 8.0 mm` between 70 mm motor bodies!), and computes positive finite mass, CoM, and wheel speed envelope (~`0.628 m/s` no-load at 150 RPM & 80 mm wheel).
  - Swapping motor (`high_speed_50to1` vs `high_torque_100to1`), wheels (`60mm`/`90mm`), mechanism (`compliant_roller_scoop`, `none_race_only`), and chassis (`round_10in`, oversized `11.0 in` custom failing sizing-box gate) updates mass, envelope, gates, and `to_mujoco_params()` deterministically.
  - **Review Focus #1 & #2:** `apply_patch({"chassis_mass_kg": 0.0})`, `apply_patch({"wheel_diameter_mm": -10.0})`, `apply_patch({"track_mm": NAN})`, and `RobotConfig.from_dict({"schema": "bad/99"}, catalog)` all return `ok == false` and leave the existing `RobotConfig` completely unchanged.
  - `RulesetWorld.build` constructs all 8 worlds deterministically (same seed → identical obstacle centers/yaws), marks `world-ccw-line-sq-enf-align` and `world-ccw-line-sq-adv-small` with `experimental_placeholder == true`, applies `v3_1x2_on_edge_actual` (`0.75 in`) vs `cad_1x1` (`1.0 in`) divider widths and `0.75 in` vs `1.0 in` lumber walls, and flips `direction == "cw"` on `world-cw-line-sq-adv-align`.
  - `RobotDynamics.wheel_commands_to_forces` respects Pololu #4754 voltage/stall torque/traction limits (`F <= mu * m * g`) and returns finite values.

- [ ] **Step 2: Run headless Godot test suite to verify failure**
  Run: `"$GODOT_BIN" --headless --path ./arena_sim/project --script res://tests/run_tests.gd`
  Expected: FAIL (`RobotConfig` / `RulesetWorld` / `RobotDynamics` missing).

- [ ] **Step 3: Implement `robot_config.gd`, `ruleset_world.gd`, and `robot_dynamics.gd`**
  Implement all presets, strict finite-range validation with atomic rollback, exact inch/meter conversions (`IN_TO_M = 0.0254`), deterministic PRNG obstacle placement across the 4 Appendix E quadrants (leaving 1 random quadrant empty per GM2), and Pololu #4754 rated-voltage linear DC motor + Coulomb traction cap dynamics.

- [ ] **Step 4: Run headless Godot tests and verify PASS**
  Expected: All suites (`test_arena_catalog.gd`, `test_robot_config_and_worlds.gd`) PASS.

- [ ] **Step 5: Commit Task 2**

---

### Task 3: Sensor Suite, 4-State EKF, Mission Controller, GM2 V3 Scoring & Arena Layout Model (`sim_core`)

**Files:**
- Create: `arena_sim/project/sim_core/sensor_suite.gd`
- Create: `arena_sim/project/sim_core/ekf_estimator.gd`
- Create: `arena_sim/project/sim_core/mission_controller.gd`
- Create: `arena_sim/project/sim_core/arena_layout_model.gd`
- Test: `arena_sim/project/tests/test_sensors_ekf_and_mission.gd`

**Interfaces:**
- Consumes: `ArenaCatalog`, `RobotConfig`, `RulesetWorld`, `RobotDynamics` (Tasks 1–2).
- Produces:
  - `SensorSuite`: `scan_tof(pose_in: Vector3, world: RulesetWorld, obstacles: Array, suite_id: String, rng: RandomNumberGenerator) -> Array[Dictionary]` (returns `{ray, range_in, expected_in, world_xy, is_vehicle, dropped}`), `VehicleMap` clusterer (`min_hits = 3`, `cluster_in = 6.0`), `read_camera(pose_in: Vector3, tag_pose_in: Vector2, tag_id: int, flag_pose_in: Vector2, flag_up: bool) -> Dictionary`, `detect_lap_line(pose_in: Vector3, prev_pose_in: Vector3, world: RulesetWorld) -> bool`.
  - `EkfEstimator`: `init_pose(pose_in: Vector3)`, `predict(encoder_delta: Vector2, gyro_rad_s: float, dt: float)`, `update_range_wall(ray_origin_local_in: Vector2, ray_angle_local: float, measured_in: float, barriers_in: Array) -> bool`, `update_stillness(gyro_rad_s: float)`, `get_pose_in() -> Vector3`, `get_errors(true_pose_in: Vector3) -> Dictionary`.
  - `MissionController`: `reset(world: RulesetWorld, cfg: RobotConfig, layout: ArenaLayoutModel, options: Dictionary)`, `load_custom_policy_json(json_text: String) -> Dictionary` (`{ok, error}`, validates `schema == "rl-policy/1"`, `weights.size() == 38`, all finite), `step(state: Dictionary, dt: float) -> Dictionary` (returns `{v_cmd, w_cmd, lift_target_m, gate_target_open, phase, score_breakdown, events, planned_path_in, ekf_pose_in, tof_hits, camera_read, human_abort}`), `build_observation(state: Dictionary) -> Array[float]` (exact 18-float `MissionSim.observe()`), `compute_score() -> Dictionary` (exact GM2 V3 `165.0 s` / `178.0 s`, split physical vs. timed parity).
  - `ArenaLayoutModel`: `from_world(world: RulesetWorld) -> ArenaLayoutModel`, `add_item(item: Dictionary) -> Dictionary`, `update_item(id: String, patch: Dictionary) -> Dictionary`, `remove_item(id: String) -> bool`, `corridor_clearance_warnings(cfg: RobotConfig) -> Array[Dictionary]`, `export_save_v1(meta: Dictionary) -> Dictionary` (`schema: "arena-sim/save/1"`), `import_save_v1(data: Dictionary, catalog: ArenaCatalog) -> Dictionary` (atomic validation + rollback).

- [ ] **Step 1: Write failing test `arena_sim/project/tests/test_sensors_ekf_and_mission.gd`**
  Assert:
  - `SensorSuite.scan_tof` classifies a plush vehicle closer than the mapped wall by `> 2.0 in` as `is_vehicle == true`, classifies bare wall hits as `is_vehicle == false`, and `VehicleMap` emits a vehicle cluster only after `>= 3` confirming hits.
  - `read_camera` sees AprilTag 41h12 and start flag inside `+4.5 in`, `±45°`, `36 in` cone and returns invisible outside range/angle.
  - `EkfEstimator` stays bounded (`< 1.5 in` RMS error) over a multi-second scripted loop with encoder/gyro noise and wall-range updates, while rejecting vehicle-occluded outliers.
  - `MissionController` supports all 5 controllers (`classical`, `sensed_recovery`, `rl_v2_policy`, `rl_v3_primary_policy`, `manual_teleop`), verifies `build_observation` length `== 18`, verifies GM2 V3 `BONUS_S = 165.0` (`+30` at `164.5 s`, `0` at `166.0 s`), `AUTO_STOP_S = 178.0`, split physical tire scoring (`+25` assigned / `+12` other red drop, `+40` assigned / `+20` other blue pickup, **revoked back to `0` if blue tire drops before Lap 3 finish**), timed parity (`8.0 s` → `+65`), straightaway white-line violation counter in `world-ccw-line-sq-enf-align`, and immediate `human_abort` when overlapping a `humans-v1` 10 in disc.
  - **Review Focus #2:** `load_custom_policy_json` rejects 37 weights, `NaN` weights, and wrong schema without overwriting the active policy; `ArenaLayoutModel.import_save_v1` rejects unknown world ID, missing items, or bad `robot_config` atomically without mutating live layout.
  - `corridor_clearance_warnings` flags tight gap `< robot_width_in` without blocking placement.

- [ ] **Step 2: Run headless Godot tests to verify failure**
  Expected: FAIL.

- [ ] **Step 3: Implement `sensor_suite.gd`, `ekf_estimator.gd`, `mission_controller.gd`, and `arena_layout_model.gd`**
  Port exact ray-box intersection, 4×4 EKF covariance update, S-curve straightaway avoidance + closed-loop pit-box alignment/drop/pickup state sequence (lift lower → 54 mm gate open → back off red tire → align blue rails → close gate → lift blue tire → retain through Lap 3), linear `tanh(W·obs + b)` policy evaluation, and atomic save validation.

- [ ] **Step 4: Run headless Godot tests and verify PASS**
  Expected: All 3 GDScript suites PASS.

- [ ] **Step 5: Commit Task 3**

---

### Task 4: 3D Workshop & Arena Scene, Dynamic Modular 6-DOF Jolt Robot Rig & Physical Tire Exchange

**Files:**
- Create: `arena_sim/project/scenes/main.tscn`
- Create: `arena_sim/project/scripts/asset_library.gd`
- Create: `arena_sim/project/scripts/quality_manager.gd`
- Create: `arena_sim/project/scripts/arena_builder.gd`
- Create: `arena_sim/project/scripts/robot_rig_3d.gd`
- Test: `arena_sim/project/tests/test_arena_3d_and_jolt_physics.gd`

**Interfaces:**
- Consumes: `ArenaCatalog`, `RobotConfig`, `RulesetWorld`, `RobotDynamics`, `ArenaLayoutModel` (Tasks 1–3).
- Produces:
  - `AssetLibrary`: `set_visual_tier(tier: String)` (`"tier1"` / `"tier0"`), `get_visual_tier() -> String`, `get_tier1_loaded_count() -> int`, `instantiate_visual(asset_id: String, fallback_size_m: Vector3, fallback_color: Color) -> Node3D` (gracefully renders Tier-0 procedural mesh until Task 7 `.glb` files exist, keeping Jolt collision shapes strictly external/invariant).
  - `QualityManager`: `apply_preset(preset: String)` (`"low"` / `"medium"` / `"high"`), `detect_default_preset() -> String`.
  - `ArenaBuilder`: `rebuild_arena(world: RulesetWorld, layout: ArenaLayoutModel, movable_plush: bool, physical_tires: bool) -> void`, `get_plush_bodies() -> Array[RigidBody3D]`, `get_red_tire() -> RigidBody3D`, `get_blue_tire() -> RigidBody3D`, `set_start_flag_up(up: bool)`, `get_arena_surface_y() -> float` (table top at `0.85 m` in workshop room).
  - `RobotRig3D`: `rebuild_from_config(cfg: RobotConfig, spawn_pose_in: Vector3, arena_y: float) -> void`, `apply_drive_command(v_cmd: float, w_cmd: float, lift_target_m: float, gate_open: float, dt: float) -> void`, `set_exploded_factor(t: float)` (`0.0..1.0`), `set_sizing_box_visible(visible: bool)`, `update_ekf_ghost(ekf_pose_in: Vector3, visible: bool)`, `get_state_snapshot() -> Dictionary` (true pose in inches, speed, tilt deg, lift height, gate open, red/blue tire contact & height, wall/plush/human contact flags), `get_onboard_camera_anchor() -> Node3D`.

- [ ] **Step 1: Write failing test `arena_sim/project/tests/test_arena_3d_and_jolt_physics.gd`**
  Instantiate `ArenaBuilder` + `RobotRig3D` inside the headless `SceneTree` with Jolt Physics and assert:
  - Table surface, 4 outer walls, center divider, pit divider, 3 pit boxes, AprilTag signposts, start flag, movable plush `RigidBody3D` bodies (`mass == 0.20 kg`), and real rigid-body red/blue spare tires (`RigidBody3D`, zero welds) spawn at exact metric coordinates converted from `field-v10.json`.
  - Switching `movable_plush = false` converts plush bodies to static/frozen rigid blockers.
  - Calling `robot.rebuild_from_config` across `square_10in` → `round_10in` → `compliant_roller_scoop` → `none_race_only` updates Jolt mass, collider geometry, and visual child nodes cleanly with zero leaked nodes or orphan references (**Review Focus #3**).
  - `set_exploded_factor(1.0)` separates deck, motors, wheels, mast, forks, and gate cleanly and `set_exploded_factor(0.0)` restores exact zero-datum assembly transforms.
  - `set_sizing_box_visible(true)` toggles the exact `0.254 m` (10 in) translucent cube cage.

- [ ] **Step 2: Run headless Godot tests to verify failure**
  Expected: FAIL.

- [ ] **Step 3: Implement `asset_library.gd`, `quality_manager.gd`, `arena_builder.gd`, `robot_rig_3d.gd`, and minimal `scenes/main.tscn`**
  Build the workshop lab bay around the 4×8 ft plywood table (`y = 0.85 m`), coordinate mapping `arena_in_to_world(x_in, y_in, z_in) -> Vector3`, Jolt `RigidBody3D` 6-DOF robot with wheel-force integration + continuous 54 mm prismatic gate & lift fork `AnimatableBody3D`/kinematic-jointed colliders (zero pickup weld!), contact monitor reporting walls, plush, humans, and tires, and `AssetLibrary` Tier-0/Tier-1 seam.

- [ ] **Step 4: Run headless Godot tests and verify PASS**
  Expected: All 4 GDScript suites PASS.

- [ ] **Step 5: Commit Task 4**

---

### Task 5: Multi-Camera Rig (Orbit, Chase, Onboard, Walkable Workshop), Sensor Overlays & Build Mode

**Files:**
- Create: `arena_sim/project/scripts/camera_rig.gd`
- Create: `arena_sim/project/scripts/sensor_overlay_3d.gd`
- Create: `arena_sim/project/scripts/build_mode_controller.gd`
- Test: `arena_sim/project/tests/test_cameras_overlays_and_build_mode.gd`

**Interfaces:**
- Consumes: `ArenaBuilder`, `RobotRig3D`, `ArenaLayoutModel`, `RobotConfig` (Tasks 2–4).
- Produces:
  - `CameraRig`: `set_mode(mode: String)` (`"orbit"`, `"chase"`, `"onboard"`, `"walk"`), `get_mode() -> String`, `toggle_walk_perspective()` (1st vs 3rd person `SpringArm3D`), `step_camera(dt: float, robot: RobotRig3D, input_state: Dictionary)`, `get_active_camera() -> Camera3D`.
  - `SensorOverlay3D`: `set_flags(flags: Dictionary)` (`tof_rays`, `camera_cone`, `planned_path`, `clearance_gaps`, `colliders`), `update_overlays(robot_state: Dictionary, mission_out: Dictionary, warnings: Array, world: RulesetWorld, arena_y: float)`.
  - `BuildModeController`: `set_active(enabled: bool)`, `is_active() -> bool`, `set_selected_kind(kind: String)` (`"plush_guide"`, `"plush_small"`, `"human_disc"`, `"tag_post"`, `"flag_post"`, `"pit_rail"`), `place_at_arena_in(pos_in: Vector2, yaw_deg: float) -> Dictionary`, `rotate_selected(delta_deg: float)`, `resize_selected(size_in: Vector2)`, `move_selected(pos_in: Vector2)`, `delete_selected() -> bool`, `get_clearance_warnings() -> Array[Dictionary]`.

- [ ] **Step 1: Write failing test `arena_sim/project/tests/test_cameras_overlays_and_build_mode.gd`**
  Assert:
  - Switching through all 4 camera modes (`orbit`, `chase`, `onboard`, `walk`) activates the matching `Camera3D` (`current == true`); `onboard` tracks `+4.5 in` forward anchor with `90°` full FOV (`±45°` half-cone); `walk` moves a `CharacterBody3D` around the table at `1x` real-time and toggles 1st/3rd person (`V`).
  - `SensorOverlay3D` toggles all 5 overlay layers cleanly and renders finite line geometry for wall vs. vehicle ToF rays, planned route, and clearance gaps.
  - `BuildModeController` places, drags, rotates (15° snap), resizes, and deletes `plush_guide`, `human_disc`, `tag_post`, and `pit_rail` items in `ArenaLayoutModel`, triggers live arena rebuild, and surfaces a clearance warning when placing a guide plush inside a tight corridor without blocking placement.

- [ ] **Step 2: Run headless Godot tests to verify failure**
  Expected: FAIL.

- [ ] **Step 3: Implement `camera_rig.gd`, `sensor_overlay_3d.gd`, and `build_mode_controller.gd`**
  Use Godot `ImmediateMesh` for fast WebGL2/Vulkan debug overlays, `SpringArm3D` for chase & 3rd-person walk camera collision pull-in, and ray-plane intersection onto `y = arena_surface_y` for Build Mode dragging.

- [ ] **Step 4: Run headless Godot tests and verify PASS**
  Expected: All 5 GDScript suites PASS.

- [ ] **Step 5: Commit Task 5**

---

### Task 6: Meeting-Ready Pit-Wall HUD, Modular Configurator UI, Assembly BOM, Mobile Touch & Main Coordinator

**Files:**
- Create: `arena_sim/project/scripts/hud_controller.gd`
- Create: `arena_sim/project/scripts/main.gd`
- Modify: `arena_sim/project/scenes/main.tscn` (attach `main.gd`)
- Test: `arena_sim/project/tests/test_hud_and_workflow.gd`

**Interfaces:**
- Consumes: All `sim_core` modules + `ArenaBuilder`, `RobotRig3D`, `CameraRig`, `SensorOverlay3D`, `BuildModeController`, `AssetLibrary`, `QualityManager` (Tasks 1–5).
- Produces:
  - `Main`: full simulation coordinator exposing scriptable automation & JS-bridge API (`window.__ARENA_SIM__` on Web): `get_diagnostics() -> Dictionary`, `apply_preset(preset_id: String)` (`"run_match"`, `"swap_parts"`, `"exploded_assembly"`, `"soft_contact_bench"`, `"edit_arena"`, `"drive_manually"`), `set_world(world_id: String, seed: int = -1)`, `set_controller(mode: String)`, `set_exchange_mode(physical: bool)`, `set_movable_plush(movable: bool)`, `apply_robot_patch(patch: Dictionary) -> Dictionary`, `set_camera_mode(mode: String)`, `set_exploded_factor(t: float)`, `set_visual_tier(tier: String)`, `set_quality_preset(preset: String)`, `import_rl_policy_json(text: String) -> Dictionary`, `export_robot_config_json() -> String`, `export_save_json() -> String`, `import_save_json(text: String) -> Dictionary`, `export_run_telemetry_json() -> String`, `step_headless_ticks(n: int)`.
  - `HudController`: compact top bar + collapsible drawers (World & Run, Swap Parts Configurator + 10 in/motor-gap badges + BOM/caliper checklist, Exploded Assembly slider, Build Mode palette, Soft-Contact Bench slot ready for Task 8, Save/RL JSON modal) + automatic iOS/touch virtual joystick & lift/gate controls.

- [ ] **Step 1: Write failing test `arena_sim/project/tests/test_hud_and_workflow.gd`**
  Instantiate `scenes/main.tscn` in headless `SceneTree` and assert:
  - All 6 one-tap presets switch camera/drawer/mode cleanly without errors.
  - **Review Focus #3:** Stepping 60 ticks in autonomous mode (`classical`, `sensed_recovery`, `rl_v2_policy`, `rl_v3_primary_policy`), then live-swapping chassis (`round_10in`), motor (`high_speed_50to1`), and mechanism (`compliant_roller_scoop`) mid-run resets EKF/score/timers cleanly and continues stepping with finite poses and zero orphan nodes.
  - Toggling Physical Jolt Exchange ↔ Timed Parity, Movable Plush ↔ Rigid Blocker, and Exploded Assembly (`0.0 ↔ 1.0`) updates diagnostics accurately.
  - `export_save_json()` → `import_save_json()` round-trips custom Build Mode items & `RobotConfig`; feeding corrupt JSON returns `ok == false` and preserves previous state atomically (**Review Focus #2**).
  - `export_run_telemetry_json()` includes world ID, catalog SHA-256, score breakdown, EKF errors, and non-qualification provenance notice.
  - Mobile touch HUD activates when `set_touch_controls_forced(true)` is called.

- [ ] **Step 2: Run headless Godot tests to verify failure**
  Expected: FAIL.

- [ ] **Step 3: Implement `hud_controller.gd`, `main.gd`, and wire `scenes/main.tscn`**
  Ensure simulation uses fixed `1/120 s` accumulator stepping (`Pause` / `0.5x..8x`) while `CameraRig` & workshop walking stay responsive at `1x`, and expose `JavaScriptBridge` hooks cleanly under `OS.has_feature("web")`.

- [ ] **Step 4: Run headless Godot tests and verify PASS**
  Expected: All 6 GDScript suites PASS.

- [ ] **Step 5: Commit Task 6**

---

### Task 7: 100% Open-Source Headless Blender 4.0.2 Procedural PBR `.glb` Pipeline (Baked AO + 3-Tier LODs)

**Files:**
- Create: `arena_sim/assets_pipeline/build_assets.py`
- Create: `arena_sim/assets_pipeline/README.md`
- Create: `arena_sim/tools/build_tier1_assets.sh`
- Create: `arena_sim/project/assets/tier1/*.glb` (18 procedural PBR `.glb` assets, `< 5 MB` total)
- Create: `arena_sim/project/data/assets-manifest.json`
- Modify: `arena_sim/project/scripts/asset_library.gd` (activate manifest-backed Tier-1 `.glb` loading + LOD distance binding)
- Test: `arena_sim/project/tests/test_tier1_pbr_assets.gd`

**Interfaces:**
- Consumes: `arena_sim/project/data/arena-catalog.json` (Task 1) and `AssetLibrary` seam (Task 4).
- Produces:
  - 18 procedural PBR `.glb` models (zero vendor CAD!): `workshop_table_4x8`, `robot_chassis_square10`, `robot_chassis_round10`, `motor_37d70l_16mm`, `wheel_60mm`, `wheel_80mm`, `wheel_90mm`, `ball_caster`, `lift_mast_assembly`, `fork_and_gate_54mm`, `roller_scoop_intake`, `sensor_bar_tof_cam`, `plush_vehicle_guide`, `plush_vehicle_small`, `human_safety_disc`, `spare_tire_elastomer`, `pit_rail_fixture`, `apriltag_flag_post`.
  - Each `.glb` has metric bottom-center normalization (`min_y == 0`), baked vertex AO (`COLOR_0`), and 3 explicit LOD mesh children (`LOD0_High`, `LOD1_Medium`, `LOD2_Low`).
  - `arena_sim/project/data/assets-manifest.json` (`schema: "arena-sim/assets-manifest/1"`, SHA-256 + byte size + LOD triangle counts, zero host paths).

- [ ] **Step 1: Write failing test `arena_sim/project/tests/test_tier1_pbr_assets.gd`**
  Assert:
  - `res://data/assets-manifest.json` lists all 18 assets with valid SHA-256 hashes, zero host paths, and total byte size `< 5 MB`.
  - `AssetLibrary` loads `>= 18` Tier-1 `.glb` scenes, every loaded asset contains `LOD0_High`, `LOD1_Medium`, `LOD2_Low` mesh nodes with baked vertex colors (`COLOR_0`), and live toggling `tier1` ↔ `tier0` leaves Jolt `CollisionShape3D` nodes on `RobotRig3D` and `ArenaBuilder` strictly identical.

- [ ] **Step 2: Run headless Godot tests to verify failure**
  Expected: FAIL (`assets-manifest.json` missing).

- [ ] **Step 3: Implement `arena_sim/assets_pipeline/build_assets.py`, `README.md`, and `arena_sim/tools/build_tier1_assets.sh`**
  Model every asset procedurally in Blender 4.0.2 `bmesh` directly from `arena-catalog.json` dimensions (using published `37D × 70L mm`, `6 × 16 mm` D-shaft motor dimensions — zero vendor STEP files), bake raycast + floor-contact vertex AO into `COLOR_0`, generate procedural high-contrast AprilTag 41h12 IDs 1–3 textures, export `LOD0_High`/`LOD1_Medium`/`LOD2_Low`, and emit `assets-manifest.json`.

- [ ] **Step 4: Run Blender build script, Godot headless import, and test suite**
  Run:
  ```bash
  bash arena_sim/tools/build_tier1_assets.sh
  "$GODOT_BIN" --headless --path ./arena_sim/project --import --quit
  "$GODOT_BIN" --headless --path ./arena_sim/project --script res://tests/run_tests.gd
  ```
  Expected: Total `.glb` pack `< 5 MB`; all 7 GDScript suites PASS.

- [ ] **Step 5: Commit Task 7**

---

### Task 8: Verified MuJoCo `4.1.0` Soft-Contact Focus Benches (Python Verifier, Analytical Fallback, Bridge & Sidecar)

**Files:**
- Create: `arena_sim/soft_contact/benches/tire_acquisition_bench/model.xml`
- Create: `arena_sim/soft_contact/benches/plush_obstacle_contact_bench/model.xml`
- Create: `arena_sim/soft_contact/benches/drivetrain_traction_curb_bench/model.xml`
- Create: `arena_sim/soft_contact/verify_mjcf.py`
- Create: `arena_sim/soft_contact/mujoco_sidecar.py`
- Create: `arena_sim/soft_contact/README.md`
- Create: `arena_sim/project/data/soft-contact-benches.json`
- Create: `arena_sim/project/sim_core/soft_contact_solver_adapter.gd`
- Create: `arena_sim/project/scripts/mujoco_bridge.gd`
- Modify: `arena_sim/project/scripts/hud_controller.gd`, `arena_sim/project/scripts/main.gd` (wire interactive Soft-Contact Focus Bench drawer & `window.__ARENA_SIM__` bench controls)
- Test: `arena_sim/project/tests/test_soft_contact_benches.gd`

**Interfaces:**
- Consumes: `RobotConfig.to_mujoco_params()` (Task 2), `HudController` / `Main` (Task 6).
- Produces:
  - `arena_sim/project/data/soft-contact-benches.json` (`schema: "arena-sim/soft-contact-benches/1"` containing verified XML strings, nominal & overload reference bands, hazard thresholds, SHA-256 hashes, and MuJoCo `4.1.0` metadata).
  - `SoftContactSolverAdapter`: `load_bench(bench_id: String, robot_params: Dictionary) -> Dictionary`, `step_analytical(cmd: Dictionary, substeps: int) -> Dictionary` (`contact_force_n`, `peak_force_n`, `compression_mm`, `displacement_mm`, `yaw_kick_deg`, `slip_ratio`, `tip_deg`, `active_hazards: Array[String]`, `all_finite: bool`), `reset_bench() -> Dictionary`.
  - `MuJoCoBridge`: `set_backend(mode: String)` (`"wasm_worker"`, `"local_sidecar"`, `"analytical_fallback"`), `set_sidecar_url(url: String) -> Dictionary` (rejects any non-loopback host outside `127.0.0.1`, `localhost`, `[::1]`), `open_bench(bench_id: String, cfg: RobotConfig)`, `step_bench(cmd: Dictionary, substeps: int) -> Dictionary`, `reset_bench()`.

- [ ] **Step 1: Author the 3 self-contained MuJoCo `4.1.0` MJCF models and write `verify_mjcf.py` (`emit` / `--check`)**
  Each MJCF model uses explicit descriptive body/geom names (zero forbidden generic names, zero external mesh/file paths) and runs deterministic nominal vs. unclamped-overload sweeps in Python `mujoco>=4.1`:
  - `tire_acquisition_bench`: nominal lift (`8 N`, centered) acquires & lifts `0.08 kg` tire cleanly; underpowered lift (`0.4 N`) triggers `mujoco_lift_stall`; excessive gate pinch (`28 N`) triggers `mujoco_gate_pinch_jam`; extreme lateral offset (`35 mm`) triggers `mujoco_tire_drop`.
  - `plush_obstacle_contact_bench`: nominal gentle nudge (`0.25 m/s`) deflects compliant plush cushion cleanly; high-speed off-center slam (`1.0 m/s`) triggers `mujoco_plush_wedge_stall` with real peak force (N) & yaw kick (deg).
  - `drivetrain_traction_curb_bench`: nominal acceleration (`0.30 m/s`) tracks cleanly; unclamped max torque on low traction (`mu = 0.25`) triggers `mujoco_wheel_slip_limit`, and hard curb impact / rapid braking triggers `mujoco_chassis_tip_risk`.

- [ ] **Step 2: Run `uv run arena_sim/soft_contact/verify_mjcf.py emit && uv run arena_sim/soft_contact/verify_mjcf.py --check`**
  Expected: All 3 MJCF models compile cleanly, pass static/hygiene audits, produce finite nominal & overload sweeps, and emit `arena_sim/project/data/soft-contact-benches.json`.

- [ ] **Step 3: Write failing GDScript test `arena_sim/project/tests/test_soft_contact_benches.gd`**
  Assert:
  - All 3 benches load from `res://data/soft-contact-benches.json` with valid MJCF XML and calibrated analytical fallback matching MuJoCo nominal & overload bands.
  - **Review Focus #1:** Unclamped overload commands fire each expected hazard (`mujoco_lift_stall`, `mujoco_gate_pinch_jam`, `mujoco_tire_drop`, `mujoco_plush_wedge_stall`, `mujoco_wheel_slip_limit`, `mujoco_chassis_tip_risk`) with `all_finite == true` and reset cleanly.
  - **Review Focus #2:** `MuJoCoBridge.set_sidecar_url("http://example.com:8765")` returns `ok == false` and preserves loopback-only default; `http://127.0.0.1:8765` succeeds.
  - Swapping `RobotConfig` motor/mass updates bench parameters propagated to `MuJoCoBridge`.

- [ ] **Step 4: Implement `soft_contact_solver_adapter.gd`, `mujoco_bridge.gd`, `mujoco_sidecar.py`, and wire Soft-Contact Bench HUD drawer**
  Bind `hud_controller.gd` bench selector, unclamped sliders (lift force, gate stroke, lateral offset, approach speed, traction), live force/deflection/slip readouts, red hazard alerts, and Reset button.

- [ ] **Step 5: Verify MJCF check + headless Godot test suite**
  Run:
  ```bash
  uv run arena_sim/soft_contact/verify_mjcf.py --check
  "$GODOT_BIN" --headless --path ./arena_sim/project --script res://tests/run_tests.gd
  ```
  Expected: PASS (8 GDScript suites).

- [ ] **Step 6: Commit Task 8**

---

### Task 9: Parametric Modular RL Trainer & Sim-to-Real Export/Import Loop (`robot-config/1` → `rl-policy/1`)

**Files:**
- Create: `arena_sim/tools/train_modular_rl.py`
- Create: `arena_sim/tools/test_train_modular_rl.py`
- Create: `arena_sim/project/tests/test_custom_rl_policy_import.gd`

**Interfaces:**
- Consumes: `robot-config/1` JSON exported by `RobotConfig` (Task 2) and `arena-catalog.json` (Task 1).
- Produces:
  - CLI `uv run --no-project --python 3.12 python -B arena_sim/tools/train_modular_rl.py --config <robot-config.json> --out <policy.json> [--generations N] [--seed S] [--emit-mjcf <robot.xml>]`
  - `rl-policy/1` JSON (`schema: "rl-policy/1"`, `weights` of length `38`, `robot_config_sha256`, `world_id`, `domain_randomization`, `train_seeds`, `eval_seeds` strictly disjoint, `eval_summary`, `provenance` honest sim-to-real disclosure).
  - Parametric MuJoCo XML snippet reflecting the customized robot dimensions/mass/track/wheel radius when `--emit-mjcf` is given.

- [ ] **Step 1: Write failing Python unit test `arena_sim/tools/test_train_modular_rl.py`**
  Assert:
  - Given a customized `robot-config/1` (e.g., `round_10in`, `high_speed_50to1`, `90mm_wide`), `train_modular_rl` runs deterministic domain-randomized CEM (perturbing traction `±20%`, motor torque `±15%`, mass `±10%`, obstacle yaw, and ToF/gyro noise) with strictly disjoint train/eval seeds, produces exactly `38` finite weights, records `robot_config_sha256`, emits valid `rl-policy/1` JSON, and is byte-identical on repeat runs with the same seed.
  - `--emit-mjcf` outputs a valid self-contained MuJoCo `4.1.0` XML that compiles cleanly with `mujoco.MjModel.from_xml_string`.
  - Rejects corrupt/invalid `robot-config/1` (negative mass or missing schema) with non-zero exit and no output written (**Review Focus #1 & #2**).

- [ ] **Step 2: Run Python test to verify failure**
  Run: `uv run --with "mujoco>=4.1,<5" python -B -m unittest arena_sim/tools/test_train_modular_rl.py -v`
  Expected: FAIL.

- [ ] **Step 3: Implement `arena_sim/tools/train_modular_rl.py`**
  Use deterministic pure-Python dynamics matching `RobotConfig` + `arena-catalog.json` (reusing the exact 18-float `observe()` + 38-weight linear `tanh` policy contract) with explicit domain randomization and optional parametric MJCF export.

- [ ] **Step 4: Write and run Godot round-trip test `arena_sim/project/tests/test_custom_rl_policy_import.gd`**
  Generate a real `rl-policy/1` JSON in a temp path from a modified `RobotConfig`, load it via `Main.import_rl_policy_json()`, step 60 ticks in `Main`, and assert finite robot motion, matched `robot_config_sha256` readout, and atomic rejection of truncated/NaN policies.

- [ ] **Step 5: Verify both Python and Godot test suites PASS**
  Expected: All PASS.

- [ ] **Step 6: Commit Task 9**

---

### Task 10: Dual MT/ST WebAssembly Shell, Lazy `@mujoco/mujoco@4.1.0` WASM Worker & Multi-Target Export

**Files:**
- Create: `arena_sim/web/coi-serviceworker.js`
- Create: `arena_sim/web/mujoco-worker.js`
- Create: `arena_sim/web/index.html`
- Create: `arena_sim/tools/install_mujoco_wasm.sh`
- Create: `arena_sim/tools/export_all.sh`

**Interfaces:**
- Consumes: `arena_sim/project/export_presets.cfg`, `tools.lock.json`, `soft-contact-benches.json`, `Main` JS hooks (Tasks 1, 6, 8).
- Produces:
  - `window.__ARENA_SIM_MUJOCO__` (`workerStarted`, `backend`, `loadBench(spec)`, `stepBench(cmd, substeps)`, `resetBench()`, `getLastState()`) — strictly lazy (`workerStarted === false` at page boot; zero CDN requests).
  - `window.__ARENA_SIM_BOOT__` (`mode`: `"mt"`/`"st"`, `crossOriginIsolated`, `iosSafari`, `reloadedOnce`, `webgl2Available`).
  - `arena_sim/dist/web/` (`index.html`, `coi-serviceworker.js`, `mujoco-worker.js`, `vendor/mujoco/{mujoco.js,mujoco.wasm}`, `st/`, `mt/`, `.nojekyll`, `build-manifest.json`) and native desktop builds (`dist/linux/`, `dist/windows/`, `dist/macos/`).

- [ ] **Step 1: Implement `install_mujoco_wasm.sh` (SHA-256 verified, reusing existing local cache if present) and `coi-serviceworker.js`**
  Verify `bash arena_sim/tools/install_mujoco_wasm.sh` extracts `arena_sim/web/vendor/mujoco/{mujoco.js,mujoco.wasm}` matching `tools.lock.json` SHA-256 (`d312a6de...`) and `--check` passes.

- [ ] **Step 2: Implement lazy ES-module `arena_sim/web/mujoco-worker.js` and dual MT/ST `arena_sim/web/index.html`**
  - `mujoco-worker.js` loads `./vendor/mujoco/mujoco.js`, compiles whichever of the 3 SoutheastCon MJCF XML benches is requested, applies `RobotConfig` parameter overrides (mass, friction, actuator torque/force), steps unclamped commands, computes contact forces, deflections, slip ratio, tip angle, and hazard flags, and checks finiteness on every step.
  - `index.html` checks WebGL2 explicitly (clear diagnostic if missing — **Review Focus #4**), detects iOS/iPadOS Safari (or `?mode=st` or blocked `sessionStorage` — **Review Focus #4**) to boot `st/index.html` immediately with zero reload loops, upgrades desktop browsers via `coi-serviceworker.js` with a 1-reload `sessionStorage` guard to boot `mt/index.html`, and exposes lazy `window.__ARENA_SIM_MUJOCO__` (`workerStarted === false` at boot).

- [ ] **Step 3: Implement `arena_sim/tools/export_all.sh` and run web + linux exports**
  Run:
  ```bash
  bash arena_sim/tools/export_all.sh --target web
  bash arena_sim/tools/export_all.sh --target linux --skip-import
  ./arena_sim/dist/linux/arena-sim.x86_64 --headless --quit-after 3
  ```
  Expected: Both `dist/web/` (with `st/`, `mt/`, `vendor/mujoco/`, `build-manifest.json`, `.nojekyll`) and `dist/linux/arena-sim.x86_64` build cleanly and headless Linux smoke test exits `0`.

- [ ] **Step 4: Commit Task 10**

---

### Task 11: 3-Pass Playwright WebAssembly E2E Verifier, GitHub Actions CI + Pages, README & Full Repo Gate

**Files:**
- Create: `arena_sim/tools/verify_web.cjs`
- Create: `arena_sim/README.md`
- Create: `.github/workflows/arena-sim-ci-pages.yml`
- Modify: `README.md` (add live GitHub Pages 3D Arena Simulator link at top alongside preserved historical `share/Showcase-v13.html`)

**Interfaces:**
- Consumes: `arena_sim/dist/web/`, `window.__ARENA_SIM__`, `window.__ARENA_SIM_MUJOCO__`, `window.__ARENA_SIM_BOOT__` (Tasks 6, 10).
- Produces:
  - `node arena_sim/tools/verify_web.cjs --dist arena_sim/dist/web --shots-dir arena_sim/dist/web-verify-screenshots` (exit `0` only when all 3 passes succeed with zero console/page/HTTP/external errors).
  - `.github/workflows/arena-sim-ci-pages.yml` deploying `arena_sim/dist/web` to GitHub Pages on `arena-sim-godot`, `main`, and `workflow_dispatch`, and uploading desktop build artifacts + verification screenshots.

- [ ] **Step 1: Implement `arena_sim/tools/verify_web.cjs` covering all 3 browser passes**
  1. **Pass 1 — Plain HTTP + iPhone 15 Pro Max / iOS Safari UA:** Direct `Web_ST` boot, `reloadedOnce === false`, mobile touch HUD active, `window.__ARENA_SIM_MUJOCO__.workerStarted === false`, non-blank WebGL2 canvas, zero errors.
  2. **Pass 2 — Plain HTTP Desktop Chromium:** COI service-worker upgrade to `Web_MT` + `sessionStorage` 1-reload guard + simulated blocked-`sessionStorage` clean `Web_ST` fallback (**Review Focus #4**).
  3. **Pass 3 — COOP/COEP Isolated Desktop Chromium (`Web_MT`, `crossOriginIsolated === true`):**
     - Verifies `workerStarted === false` at boot, Tier-1 PBR loaded (`>= 18` assets) + live `tier1` ↔ `tier0` toggle;
     - Switches across worlds (`world-ccw-line-sq-adv-align`, `world-cw-line-sq-adv-align`, `world-ccw-line-sq-enf-align` placeholder badge);
     - Swaps robot parts live (`round_10in` + `high_speed_50to1` + `compliant_roller_scoop`), verifies mass/10 in/motor-gap gate updates & zero errors;
     - Tests Exploded Assembly slider (`0.0 → 1.0 → 0.0`) + 10 in sizing-box cage;
     - Tests all 4 cameras (`orbit`, `chase`, `onboard`, `walk`) + ToF/EKF overlays;
     - Tests Build Mode placing a plush vehicle + `humans-v1` disc and verifying live clearance warning;
     - Tests autonomous stepping (both Physical Jolt Exchange and Timed Parity toggle) + custom `rl-policy/1` import & corrupt-policy atomic rollback;
     - Tests lazy real `@mujoco/mujoco@4.1.0` WASM Web Worker across all 3 benches: nominal pass AND unclamped overload hazards (`mujoco_lift_stall` / `mujoco_gate_pinch_jam`, `mujoco_plush_wedge_stall`, `mujoco_wheel_slip_limit`) + clean reset (`workerStarted === true` only after bench opened);
     - Tests `arena-sim/save/1` round-trip + corrupt-save atomic rollback + Run Telemetry JSON export;
     - Captures visual screenshots to `arena_sim/dist/web-verify-screenshots/` and asserts zero console/page/HTTP/external requests.

- [ ] **Step 2: Run Playwright E2E verifier and visually inspect key screenshots**
  Run: `node arena_sim/tools/verify_web.cjs --dist arena_sim/dist/web --shots-dir arena_sim/dist/web-verify-screenshots`
  Expected: Exit `0` with all 3 passes green. Read screenshots with `read_file` to verify clean 3D rendering, PBR lighting, exploded view, onboard cam, and HUD layout.

- [ ] **Step 3: Write `arena_sim/README.md`, `.github/workflows/arena-sim-ci-pages.yml`, and update top of `README.md`**
  Keep `share/Showcase-v13.html` untouched and linked right below the new live hosted GitHub Pages link (`https://dylanstechmann.github.io/roboticThingAvoidance/`), preserving honest personal hobby/learning + AI-assisted framing and non-qualification notices.

- [ ] **Step 4: Run complete end-to-end verification including legacy `node tools/check-all.js` (Review Focus #5)**
  Run:
  ```bash
  python3 -B arena_sim/tools/sync_repo_data.py --check --offline
  python3 -B -m unittest arena_sim/tools/test_sync_repo_data.py -v
  uv run --with "mujoco>=4.1,<5" python -B -m unittest arena_sim/tools/test_train_modular_rl.py -v
  uv run arena_sim/soft_contact/verify_mjcf.py --check
  GODOT_BIN="$(bash arena_sim/tools/install_godot.sh --check)"
  "$GODOT_BIN" --headless --path ./arena_sim/project --script res://tests/run_tests.gd
  node arena_sim/tools/verify_web.cjs --dist arena_sim/dist/web --shots-dir arena_sim/dist/web-verify-screenshots
  node tools/check-all.js
  ```
  Expected: Every `arena_sim` suite green AND `node tools/check-all.js` passes **49/49** steps with working tree unchanged.

- [ ] **Step 5: Run `secrets-guard --staged` (if installed) and commit Task 11**
  Confirm `git status` clean on `arena-sim-godot` and `origin/main` untouched.
