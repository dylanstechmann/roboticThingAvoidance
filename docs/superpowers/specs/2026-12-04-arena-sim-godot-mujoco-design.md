# Design Document — `roboticThingAvoidance` Interactive 3D Arena, Modular Robot Configurator & Soft-Contact Simulator (`arena_sim`)

**Date:** 2026-12-04  
**Repository:** `dylanstechmann/roboticThingAvoidance` *(new self-contained `arena_sim/` subsystem on branch `arena-sim-godot`, branched cleanly from `ai-orchestration` `HEAD` `b29f20a`; `origin/main` stays untouched as the instant revert baseline; static browser build deployed via GitHub Pages)*  
**Framing:** Personal hobby and learning project for the IEEE SoutheastCon 2027 Stock Car Race (AI-assisted engineering, modeling, and simulation; 100% open-source toolchain; **nothing here is a measured, fabricated, or competition-qualified robot**—sim-to-real transfer still requires physical caliper checks and bench polishing outside simulation).  
**Selected Stack:** **Approach A** — **Godot 4.7.2-stable + Jolt Physics** (single codebase exporting **dual Multi-Threaded / Single-Threaded WebAssembly** for GitHub Pages + **native desktop Vulkan Forward+**) + **lazy `@mujoco/mujoco@4.1.0` WASM Web Worker** for verified soft-contact tire/plush/traction focus benches + **headless Blender 4.0.2 procedural PBR `.glb` pipeline** with baked vertex AO and 3-tier LODs.

---

## 1. Intent & Why

This project serves two connected goals for the IEEE SoutheastCon 2027 Stock Car Race:
1. **A live, shareable 3D showcase & collaborative sandbox for club members (including on iPhone Safari at meetings):** Anyone with the GitHub Pages link can open a crisp, true-scale 4×8 ft SoutheastCon 2027 arena, watch or drive the robot across all 8 ruleset worlds, inspect an **exploded assembly & 10 in sizing-box view**, drag obstacles around live, and **swap robot components** (chassis shape, drive motors, wheels, pickup mechanism, sensor suite) to immediately re-simulate their own hardware ideas.
2. **A realistic, flexible fabrication-to-RL simulation pipeline:** Instead of treating the browser 3D viewer as a passive level-plane animation disconnected from real physics and reinforcement learning, `arena_sim` unifies:
   - **6-DOF Jolt rigid-body physics** in the full 4×8 ft arena (real wheel traction, slip/tip, physical spare-tire drop/pickup & Lap-3 retention, movable compliant plush toys);
   - **Verified MuJoCo `4.1.0` soft-contact benches** (compliant tire-fork-gate contact, plush deflection, drivetrain curb/slip dynamics) running client-side in a lazy WebAssembly Worker and headlessly in Python;
   - **A parametric Robot Configuration & RL Export/Import Seam (`robot-config/1` → parametric MJCF / Python DR trainer → hot-loadable `rl-policy/1`)**, so once teammates settle on hardware choices, they can train realistic domain-randomized policies on that exact configuration, test them live in 3D, and use the exploded assembly visualization & BOM checklist as their physical build reference before real-world bench polishing.

Today, `roboticThingAvoidance` splits into a headless Python stack (`software/stockcar/`) and an 8.8 MB single-file Three.js 0.170 + Rapier 0.12 page (`share/Showcase-v13.html`) that is orbit-only, level-plane constrained, relies on archived vendor STEP geometry now marked historical-only by the November 7 **no vendor CAD** rule (`AGENTS.md`), and fails in iOS Files/Mail previews (`share/HOST-V13.txt`). `arena_sim` carries over the proven Godot 4.7.2 + Jolt + MuJoCo 4.1.0 WASM + Blender PBR/AO/LOD architecture from `living-settlement-sim` while keeping every sealed `v13`/historical artifact and all 49 steps of `node tools/check-all.js` untouched and green.

---

## 2. Goals, Non-Goals & Anti-Goals

### Goals
1. **Modular Robot Part Configurator & Live Re-Simulation (inspired by `living-settlement-sim`'s Workshop):**
   - Team members can swap hardware modules live inside the 3D simulator and immediately re-simulate without editing code:
     - **Chassis Base:** `square_10in` (default 10×10 in), `round_10in` (10 in diameter), or custom width/length/deck-height within editable sliders.
     - **Drive Motor / Gearbox Preset:** `pololu_4754_70to1` (published baseline: 12 V, 150 RPM, 27 kg·cm stall, 205 g, 37D×70L mm, 6×16 mm D-shaft from `docs/motor-dimensions-published.md`), `high_speed_50to1` (200 RPM, 19 kg·cm), `high_torque_100to1` (100 RPM, 38 kg·cm), or custom motor voltage/RPM/stall-torque/mass inputs.
     - **Wheel & Track Assembly:** `80mm_rubber` (default, 190 mm track), `60mm_high_grip`, `90mm_wide`, plus editable wheel diameter, track width, and surface friction coefficient (`μ`).
     - **Tire Pickup Mechanism:** `fork_and_54mm_gate` (dual lifting forks + continuous 54 mm prismatic front gate), `compliant_roller_scoop` (wider forgiving intake funnel + top retention bar), or `none_race_only` (lighter chassis skipping the +65 tire exchange for pure lap speed).
     - **Sensor Suite:** `tof_5ray_plus_cam` (5-ray `VEHICLE_RAYS` + forward AprilTag/flag cam + downward reflectance), `tof_9ray_wide_plus_cam` (9-ray wide forward arc), or `reflectance_and_cam_only` (no vehicle ToF—demonstrating sensing limits honestly).
   - **Live Engineering Gate & Physics Recalculation:** Every part swap immediately updates total mass, center of mass, maximum wheel speed/acceleration/U-turn envelope, Jolt 3D colliders/mass/inertia, parametric MuJoCo bench parameters, and live **engineering gate badges**:
     - **10 in Sizing-Box Check** (PASS/FAIL against GM2 10.0 in cube, with toggleable translucent 10 in sizing-box cage around the robot);
     - **Motor-Body Gap Check** (computed honestly from track width and motor body length against the 8.0 mm project gate—retaining failures honestly rather than hiding them!).
2. **Exploded Fabrication / Assembly Visualization & Build Checklist:**
   - Dedicated **Assembly / Fabrication Mode** (building on `Showcase-v13`'s assembly sequence with Blender PBR lighting):
     - Smooth **Exploded ↔ Assembled** slider + step-by-step assembly playback showing how the currently configured modular parts seat together (deck, risers, motors, hubs, wheels, caster, lift mast, forks, 54 mm sliding gate, sensor bar, camera mast, flag servo).
     - Live parametric BOM, printed-part dimensions (mm), mass rollup, provenance tags (`open_source_parametric`, `published_spec_not_measured`), and an explicit **Pre-Build Caliper & Bench Polishing Checklist** distinguishing simulated values from physical measurements.
3. **Interactive 6-DOF 4×8 ft SoutheastCon 2027 Arena (`arena_sim/project/`):**
   - Single Godot 4.7.2 + Jolt Physics codebase exporting **dual MT/ST WebAssembly** (GitHub Pages, zero CDN requests) + **native desktop Vulkan Forward+** (Linux, Windows, macOS).
   - True-scale metric scene (`1 unit = 1 meter`: `96 in × 48 in` = `2.4384 m × 1.2192 m` plywood arena on a workshop table inside an inspectable lab room).
   - **Physics Authority:** **Jolt `RigidBody3D` is the sole live 3D physics authority** during arena runs (wheel force/torque integration, solid static walls and dividers, real slip/tip, real fork-gate-tire collisions). `sim_core` is the pure, render-free GDScript brain (controller, sensor suite, 4-state EKF, ruleset worlds, GM2 V3 scoring, modular robot config validator, atomic saves) verified headlessly in unit tests (both 2D `MissionSim` parity checks and Jolt scene physics tests).
   - **Plush Obstacle Physics (Movable Default + Rigid Toggle):** Plush vehicle obstacles default to **movable lightweight Jolt `RigidBody3D` bodies (`0.20 kg`, realistic foam/fabric friction)** so when the 1.35 kg robot clips a guide-size plush toy (`8.55 × 8.2 in`) in an unavoidable tight corridor, it physically nudges/rotates the plush with realistic drag, yaw kick, and logged vehicle-contact penalties—matching physical stuffed toys on plywood. A live **Movable Plush ↔ Rigid Blocker** toggle lets teammates also stress-test immobile rigid obstacles and stall recovery.
4. **Live Ruleset Worlds, Field Geometry & Exact GM2 V3 Scoring:**
   - Synced read-only from working-tree files (`derived/organizer-cad-v10/field-v10.json`, `software/stockcar/ruleset.py`, `software/stockcar/obstacles.py`, `software/stockcar/humans.py`, `software/stockcar/sensors_camera.py`, `software/stockcar/sensors_vehicle.py`, `software/stockcar/lapmodel.py`, `derived/rl-v2/trained-weights.json`, `derived/rl-v3/world-ccw-line-sq-adv-align/trained-weights.json`, and `docs/motor-dimensions-published.md`) via deterministic `arena_sim/tools/sync_repo_data.py` (`emit` / `--check --offline`) into `arena_sim/project/data/arena-catalog.json`.
   - Select any of the **8 ruleset worlds**:
     - 6 functional worlds (`world-ccw-line-sq-adv-align` default, `world-ccw-gate-sq-adv-align`, `world-ccw-line-rd-adv-align`, `world-ccw-gate-rd-adv-align`, `world-ccw-line-sq-adv-yaw`, `world-cw-line-sq-adv-align`).
     - 2 clearly badged **experimental placeholder** worlds (`world-ccw-line-sq-enf-align` counting straightaway white-line crossing violations; `world-ccw-line-sq-adv-small` using the unverified `8.0 × 4.0 in` `SMALL_TOY` placeholder)—always visibly marked *"Experimental placeholder — not an organizer ruling"*.
   - Live wall/divider thickness selector (`cad_1x1`, `v3_1x2_on_edge_actual`, `v3_1x2_flat_actual`, `1.0 in` CAD vs `0.75 in` actual 1×4 lumber walls) and deterministic layout seed selector (`0..119`, marking train `0..99` vs eval `100..119`).
   - **Exact GM2 V3 / `lapmodel.py` Scoring (390 robot pts model):**
     - Green start (`+10`), course entry (`+25`), 3 laps completed within `AUTO_STOP_S = 178.0 s` (hard match cap `180.0 s`) (`+100`), speed bonus under `BONUS_S = 165.0 s` (`+30`), pit-box parking ≥75% overlap (`+15`), per-lap zero-wall-contact (`3 × 15`), per-lap zero-vehicle-contact (`3 × 25`), finish flag raised (`+25`).
     - **Tire Exchange Modes (Toggleable, Physical Default):**
       - **Physical Jolt Exchange (Default for both Autonomous and Manual Teleop):** Robot starts carrying a real rigid-body red spare tire on its forks/scoop (when a pickup mechanism is equipped), navigates into the assigned 12×12 in pit box, executes closed-loop pit alignment + continuous 54 mm gate & lift sequence to drop the red tire and acquire the fresh blue tire from proposed pit-box rails, and must retain the blue tire physically through Lap 3. Scored with exact **GM2 V3 split credit**: red tire dropped (`+25` assigned box / `+12` other box) + blue tire acquired (`+40` assigned / `+20` other, **revoked if dropped before finish**). Zero fake pickup welds—real friction/fork/gate contacts govern whether the tire stays seated!
       - **Timed Exchange (`MissionSim` Parity Toggle):** Uses `lapmodel.py`'s `8.0 s` pit exchange timer and monolithic `+65` credit so autonomous runs can be compared apples-to-apples against `software/stockcar/` benchmarks (`full-mission-v10`, `rl-v2`, `rl-v3`).
5. **Autonomous Controllers, RL Policy Loader & Manual Teleop (Zero Artificial Safety Lockouts):**
   - **Five selectable drive modes** operating on the live modular Jolt 6-DOF robot:
     1. **`classical`** — Supervised classical route planner & S-curve straightaway avoidance + closed-loop pit exchange controller.
     2. **`sensed_recovery`** — Sensed-only navigation driven solely by the configured ToF range ring, `VehicleMap` cluster prior (`min_hits = 3`), camera AprilTag 41h12 (`IDs 1–3`) majority vote, start-flag cone, and downward checkered-band detector—never reading oracle obstacle positions.
     3. **`rl_v2_policy`** — Runs the exact 38-weight linear `tanh` policy from `derived/rl-v2/trained-weights.json` (labeled *"Trained on v10 CCW gate"*).
     4. **`rl_v3_primary_policy`** — Runs the checked-out primary-world 38-weight policy from `derived/rl-v3/world-ccw-line-sq-adv-align/trained-weights.json` (labeled *"Trained on world-ccw-line-sq-adv-align"*), plus **Custom `rl-policy/1` JSON Import** so any policy newly trained for a modified robot config can be dropped straight into the browser and evaluated live!
     5. **`manual_teleop`** — Direct keyboard (`WASD`/Arrows, `Q`/`E` lift, `F` 54 mm gate, `Space` brake/e-stop) plus automatic mobile touch joystick & lift/gate controls on iOS/touchscreens.
   - **Time Controls:** Tactical `Pause` (camera & workshop inspection stay `1x`), `0.5x / 1x / 2x / 4x / 8x` sim rate, fixed `1/120 s` physics step, and Reset.
6. **Parametric RL Training & Sim-to-Real Export Seam (`arena_sim/tools/train_modular_rl.py` + `robot-config/1`):**
   - Clicking **Export Robot Config + RL Package** downloads a versioned `robot-config/1` JSON capturing every swapped part (chassis, motors, wheels, mass, friction, mechanism, sensors, world).
   - An offline Python helper (`arena_sim/tools/train_modular_rl.py`) ingests any `robot-config/1` JSON, generates a matching parametric MuJoCo MJCF model for verification, runs a deterministic domain-randomized CEM policy trainer (perturbing traction `±20%`, motor torque `±15%`, mass `±10%`, obstacle yaw, and ToF/gyro sensor noise), and emits a self-contained `rl-policy/1` JSON that loads straight back into the live 3D browser simulator—giving teammates a genuine **"modify parts → train realistic policy → verify in 3D → assemble hardware"** loop!
7. **Multi-Camera, Walkable Workshop & Live Sensor/EKF Overlays:**
   - **Four Camera Modes (`1`–`4` or HUD buttons; `V` toggles 1st/3rd person in Walk mode):**
     1. **Pit-Wall Orbit** (default) — Clean overview of the 4×8 ft arena & workshop table.
     2. **Chase Cam** — `SpringArm3D` follow behind the robot.
     3. **Robot Onboard Camera** — Mounted at `+4.5 in` forward, `±45°` half-cone FOV, `36 in` range marker (`sensors_camera.py`), showing real line-of-sight to AprilTag 41h12 pit boxes, start flag, checkered line, and plush vehicles.
     4. **Walkable Workshop Inspector** — Walk (`WASD`, `Shift` sprint, `C` crouch to table level) around the 4×8 ft practice table inside the workshop bay.
   - **Live Overlays:** Forward ToF rays (wall vs. vehicle-classified vs. dropout), camera frustum & AprilTag/flag lock sightlines, **4-state EKF Pose Ghost** (`[x, y, θ, gyro_bias]` matching `software/stockcar/estimator.py` with live RMS error in inches & degrees), planned path & corridor clearance gaps, 10 in sizing-box cage, and Jolt collision wireframes.
8. **Freeform Runtime Arena Editor ("Build Mode" `B`):**
   - Place, drag, rotate (continuous or 15° snap), resize, or delete plush vehicle obstacles, `humans-v1` 10 in static safety discs (separate immediate-abort safety channel), AprilTag/start-flag test posts (QA02/QA08), and proposed pit-rail fixtures live on the arena floor—recomputing the local 2D navigation/passability grid asynchronously with live corridor clearance warnings and zero hard lockouts.
9. **100% Open-Source Headless Blender 4.0.2 PBR `.glb` Pipeline (`arena_sim/assets_pipeline/`):**
   - Zero vendor CAD. Procedurally builds metric-scaled PBR `.glb` models with **baked vertex AO** and **3-tier LODs (`LOD0_High`, `LOD1_Medium`, `LOD2_Low`)**: workshop lab bay, 4×8 ft plywood table with painted markings/checkered band/pit boxes/start box, interchangeable lumber walls & dividers, modular square & round 10 in robot chassis, published-dimension 37D×70L motors, 60/80/90 mm wheels, ball caster, lift mast, dual forks, 54 mm sliding gate, compliant roller scoop, ToF bar, camera mast, flag servo, guide & small-toy plush vehicles, 10 in human safety marker, red & blue spare tires, proposed pit rails, AprilTag 41h12 signposts (IDs 1–3), and animated start-flag tower.
   - Live **Tier-1 PBR ↔ Tier-0 Blockout** toggle + **Low / Medium / High** graphics presets; Jolt collision shapes stay strictly invariant across tiers.
10. **Verified MuJoCo `4.1.0` Soft-Contact Focus Benches (`arena_sim/soft_contact/`):**
    - Self-hosted Apache-2.0 `@mujoco/mujoco@4.1.0` WASM inside a **lazy ES-module Web Worker** (`arena_sim/web/mujoco-worker.js`, strictly idle with `workerStarted === false` at boot, zero CDN calls), calibrated Kelvin-Voigt analytical fallback in `SoftContactSolverAdapter`, optional loopback-only Python HTTP sidecar (`127.0.0.1`/`localhost`/`[::1]`), and offline Python verifier (`verify_mjcf.py --check`).
    - **Three focused benches** automatically seeded from the user's currently configured robot parts (mass, motor stall torque, wheel radius, track, mechanism choice) with unclamped operator controls and real failure alarms:
      1. **`tire_acquisition_bench`** — Forks + continuous 54 mm sliding gate (or roller scoop) acquiring/lifting/releasing a compliant elastomer spare tire on rails (`mujoco_lift_stall`, `mujoco_gate_pinch_jam`, `mujoco_tire_drop`).
      2. **`plush_obstacle_contact_bench`** — Configured 10 in bumper contacting a deformable multi-body plush obstacle in a tight corridor (`mujoco_plush_wedge_stall`, peak contact N, deflection mm, yaw kick deg).
      3. **`drivetrain_traction_curb_bench`** — 6-DOF 2-wheel + caster drivetrain anchored to the selected motor preset testing acceleration slip, emergency braking, 7.5 in U-turn outer-wheel saturation, and divider-edge bump tip stability (`mujoco_wheel_slip_limit`, `mujoco_chassis_tip_risk`).
11. **Atomic Saves, Run Telemetry Exports, CI & GitHub Pages Delivery:**
    - Atomic versioned `arena-sim/save/1` scenario + robot-config save/load (strict validation + rollback on corrupt payloads) and honest Run Telemetry JSON export.
    - Headless GDScript test suite (`arena_sim/project/tests/run_tests.gd`), Python catalog-sync + MJCF + modular RL trainer unit tests, 3-pass Playwright WebAssembly E2E verifier (`arena_sim/tools/verify_web.cjs`: iPhone 15 Pro Max Safari ST, plain-HTTP Desktop COI upgrade + guard, and isolated Desktop MT with live part swap + physical tire run + lazy MuJoCo 4.1.0 WASM bench + zero console/page/external errors), headless Linux native binary smoke test, and `.github/workflows/arena-sim-ci-pages.yml` deploying GitHub Pages from `arena-sim-godot` (and `main` when promoted) + `workflow_dispatch`.
    - `README.md` top links updated on `arena-sim-godot` to showcase the live hosted simulator while preserving `share/Showcase-v13.html` untouched as historical offline archive, and keeping all 49 existing steps of `node tools/check-all.js` green.

### Non-Goals
- **No modifications to sealed/pinned files** (`share/Showcase-v13.html`, `derived/*-vN/`, `VERIFIED-FACTS.md`, `RULES-AND-SOURCES.md`, `software/stockcar/`, `firmware/`, or root `tools/`).
- **No vendor CAD or proprietary applications** for any new geometry.
- **No cloud servers, external CDNs, or voice/LLM chat bloat:** 100% static client-side execution focused strictly on competition robotics.
- **No unsubstantiated zero-shot real-world guarantee:** While the modular RL + MuJoCo pipeline aims to minimize physical iteration, every screen and export honestly discloses that bench calibration and physical field polishing remain required.

### Anti-Goals
- **No fake passes, tire welds, or silent safety clamping:** Unsafe speeds, underpowered lifts, oversized part swaps (violating the 10 in cube or 8 mm motor gap), misaligned pickups, or cramped obstacle layouts must fail visibly and honestly.
- **No breaking `node tools/check-all.js` (49/49) or `tests/folder-breakdown.test.js`:** All new tools live cleanly inside `arena_sim/tools/`.
- **No iPhone Safari reload loops or boot-time WASM bloat:** Guarded `coi-serviceworker.js`, immediate iOS ST fallback with touch HUD, and lazy MuJoCo WASM loading (`workerStarted === false` at boot).
- **No overwriting `origin/main` or discarding uncommitted Nov 16 work on `ai-orchestration`.**

---

## 3. Constraints & Browser / Hardware Architecture

- **Pinned 100% Open-Source Toolchain (`arena_sim/project/tools.lock.json`):** Godot `4.7.2-stable` (MIT) + export templates (SHA-256 verified), Jolt Physics (MIT), `@mujoco/mujoco@4.1.0` WASM + Python `mujoco` (Apache-2.0, SHA-256 verified), Blender `4.0.2` (GPL), `coi-serviceworker.js` (MIT), Playwright Chromium.
- **Dual MT/ST WebAssembly Static Hosting (`arena_sim/web/index.html`):**
  - Desktop Chrome/Edge/Firefox: `coi-serviceworker.js` with `sessionStorage` 1-reload guard → `crossOriginIsolated === true` → Multi-Threaded Jolt WASM (`dist/web/mt/`).
  - iPhone / iOS & iPadOS Safari (and `?mode=st` or non-isolated fallback): immediate Single-Threaded WASM-SIMD (`dist/web/st/`) with zero reload loops and adaptive on-screen touch HUD.
  - Lazy MuJoCo WASM Worker (`dist/web/mujoco-worker.js` + `dist/web/vendor/mujoco/`): starts only when the user opens or steps a Soft-Contact Bench.
  - WebGL 2 (`gl_compatibility`) in browser today (portable `StandardMaterial3D`, ready for Godot's upstream WebGPU backend) and Vulkan Forward+ on native desktop (Linux/Windows/macOS).
- **Scalable Quality Tiers (`Low` / `Medium` / `High`, auto-detected + user toggle):** Low (baked vertex AO, no shadow cascades, LOD2, `< 512 MB` mobile RAM), Medium (2K shadows, PBR maps, LOD1/LOD0, 60 fps iPhone/laptop target), High (soft shadows, MSAA, full LOD0, desktop/Vulkan).

---

## 4. Approaches Considered & Selected

| Approach | Summary & Trade-Offs | Decision |
| --- | --- | --- |
| **A. Godot 4.7.2 + Jolt Physics (Dual MT/ST WebAssembly + Native Desktop) + Lazy MuJoCo 4.1.0 WASM + Blender PBR/AO/LOD** | Mirrors `living-settlement-sim` with all tools already cached locally. Real 6-DOF arena, modular part configurator, exploded assembly view, walkable/onboard/chase/orbit cameras, runtime obstacle editor, native desktop Vulkan builds, clean iPhone Safari ST support, and verified MuJoCo 4.1.0 soft-contact benches + parametric RL export/import seam. Trades single offline HTML file for a ~20–30 MB cached GitHub Pages bundle and GDScript `sim_core` synced from repo JSON. | **Selected by owner** |
| **B. Modern Three.js (WebGPU/WebGL2) + Full-Arena MuJoCo 4.1.0 WASM + Blender PBR** | Lightweight ~5–8 MB load, WebGPU today, unified MuJoCo physics engine. Lacks built-in 3D editor & native desktop binaries; cameras, touch HUD, LODs, and runtime editor must be hand-built; tight single-threaded contact budget on iOS Safari. | Not selected |
| **C. Incremental Three.js v14 Single-File Offline HTML + Embedded MuJoCo Bench** | Preserves single offline HTML file. Produces a 15+ MB single file while retaining flat level-plane Three.js/Rapier limitations and iOS local-preview friction. | Rejected |

---

## 5. Core System Architecture

### 5.1 Repository Layout (Isolated Under `arena_sim/`)
- `arena_sim/project/` — Godot 4.7.2 + Jolt project (`project.godot`, `export_presets.cfg`, `tools.lock.json`):
  - `sim_core/` — Pure, render-free deterministic GDScript modules (headlessly unit-tested without GPU):
    - `arena_catalog.gd` — Loader & SHA-256 provenance validator for `data/arena-catalog.json`.
    - `robot_config.gd` — Modular robot part catalog, mass/CoM/envelope/10 in sizing-box/8 mm motor-gap calculator, `robot-config/1` JSON serializer/validator, and MuJoCo parameter projection.
    - `ruleset_world.gd` — All 8 ruleset worlds, lumber/CAD wall & divider variants, quadrant obstacle placement matching `stockcar/field.py` and `stockcar/obstacles.py`.
    - `robot_dynamics.gd` — Differential-drive motor/traction/yaw dynamics parameterized by `RobotConfig` (Pololu #4754 baseline + swappable motor/wheel presets).
    - `sensor_suite.gd` — Configurable ToF range-ring wall-vs-vehicle classifier (`VEHICLE_RAYS` 5-ray / 9-ray / off), `VehicleMap` clusterer, camera AprilTag 41h12 (`+4.5 in`, `±45°`, `36 in`) & start-flag visibility model, downward checkered-band detector.
    - `ekf_estimator.gd` — 4-state `[x, y, θ, gyro_bias]` EKF matching `software/stockcar/estimator.py`.
    - `mission_controller.gd` — Competition state machine, classical route/S-curve planner + closed-loop pit tire exchange controller, sensed-blocker recovery, `rl-v2` / `rl-v3` / custom `rl-policy/1` 38-weight linear `tanh` policy runner, manual teleop pass-through, and exact GM2 V3 (`165 s` bonus, `178 s` auto-stop, split physical tire vs. timed parity) scoring.
    - `arena_layout_model.gd` — Build Mode obstacle/human/post/fixture state, async local passability checker, and atomic `arena-sim/save/1` serializer/validator.
    - `soft_contact_solver_adapter.gd` — Calibrated Kelvin-Voigt analytical fallback + state contract for the 3 MuJoCo `4.1.0` benches.
  - `scripts/` — 3D scene controllers & bridges:
    - `main.gd` — Scene coordinator, time controls, part-swap hot-rebuild, JS/Web diagnostics (`window.__ARENA_SIM__`).
    - `arena_builder.gd` — True-scale workshop room, 4×8 ft table, walls/dividers, pit boxes, AprilTags, start flag, movable/rigid plush vehicles, human markers, red/blue spare tires, and proposed pit rails.
    - `robot_rig_3d.gd` — Jolt `RigidBody3D` 6-DOF robot rebuilt dynamically from `RobotConfig` (chassis, articulated wheels, lift carriage, continuous 54 mm sliding gate or roller scoop, sensor bar, onboard cam, EKF ghost, 10 in sizing-box cage, and smooth **Exploded ↔ Assembled** animation).
    - `camera_rig.gd` — Orbit, Chase (`SpringArm3D`), Robot Onboard Cam, and Walkable Workshop Inspector (`CharacterBody3D` 1st/3rd person).
    - `sensor_overlay_3d.gd` — ToF rays, camera frustum, planned route, corridor clearance indicators, and Jolt collider wireframes.
    - `build_mode_controller.gd` — Raycast placement, drag, rotate, resize, delete, and live clearance warnings.
    - `mujoco_bridge.gd` — Browser lazy WASM Worker / desktop loopback sidecar / analytical fallback bridge parameterized by active `RobotConfig`.
    - `asset_library.gd` — Tier-1 PBR `.glb` loader with 3-tier LODs + live Tier-1 ↔ Tier-0 blockout toggle.
    - `quality_manager.gd` — Low/Medium/High quality tier auto-detection & override.
    - `hud_controller.gd` — Clean meeting-ready HUD with instant presets (*Run Match*, *Swap Parts*, *Exploded Assembly*, *Soft-Contact Bench*, *Edit Arena*, *Drive Manually*), world/controller/camera switchers, live score/EKF/contact/gate readouts, RL policy/config JSON import-export, and mobile touch controls.
  - `assets/tier1/` — Tracked Blender PBR `.glb` assets (`< 5 MB` total).
  - `data/` — Synced `arena-catalog.json`, `assets-manifest.json`, and `soft-contact-benches.json`.
  - `tests/` — Headless GDScript test suite (`run_tests.gd` discovering all `test_*.gd`).
- `arena_sim/assets_pipeline/` — `build_assets.py` (Blender 4.0.2 headless procedural PBR + baked vertex AO + 3-tier LOD `.glb` builder) + `README.md`.
- `arena_sim/soft_contact/` — `benches/{tire_acquisition_bench,plush_obstacle_contact_bench,drivetrain_traction_curb_bench}/model.xml`, `verify_mjcf.py` (`emit` / `--check`), optional loopback-only `mujoco_sidecar.py`, and `README.md`.
- `arena_sim/web/` — `index.html`, `coi-serviceworker.js`, `mujoco-worker.js` (gitignored `vendor/mujoco/`).
- `arena_sim/tools/` — `sync_repo_data.py`, `train_modular_rl.py` (with unit tests), `build_tier1_assets.sh`, `install_godot.sh`, `install_mujoco_wasm.sh`, `export_all.sh`, `verify_web.cjs`.
- `.github/workflows/arena-sim-ci-pages.yml` — Automated verification (`sync_repo_data.py --check`, `verify_mjcf.py --check`, `train_modular_rl.py` unit tests, headless Godot tests, dual MT/ST WebAssembly + native desktop export, headless Linux binary smoke test, Playwright 3-pass E2E, existing `node tools/check-all.js` check) and GitHub Pages deployment on `arena-sim-godot`, `main`, and `workflow_dispatch`.
- `.gitignore` additions — Ignore `arena_sim/project/.godot/`, `arena_sim/dist/`, `arena_sim/web/vendor/`, and `.superpowers/`.

### 5.2 Phased Delivery Milestones
1. **Milestone 1 — Core 6-DOF Godot/Jolt Arena, Modular Robot Configurator, Exploded Assembly, Physical Pit Exchange, 8 Worlds, Controllers, EKF/Sensors, Build Mode & Dual MT/ST Web Export:**
   - `sync_repo_data.py`, pure `sim_core` (modular `RobotConfig` + 10 in/motor-gap gates, 8 worlds, Jolt-driven dynamics, ToF/camera/checkered sensors, 4-state EKF, classical + sensed-recovery + `rl-v2`/`rl-v3`/custom `rl-policy/1` + manual teleop, physical Jolt tire exchange + timed parity toggle, exact GM2 V3 `165 s`/`178 s` split/monolithic scoring, Build Mode & `arena-sim/save/1`), full 3D scene with Tier-0 clean parametric meshes, Exploded Assembly mode, 4 cameras, live overlays, headless GDScript test suite, dual MT/ST WebAssembly + native desktop export, and initial Playwright verification.
2. **Milestone 2 — 100% Open-Source Blender 4.0.2 PBR `.glb` Pipeline (Baked Vertex AO + 3-Tier LODs):**
   - Headless `build_assets.py` authoring all arena, modular robot parts, mechanisms, plush vehicles, AprilTag 41h12 boards, start flag, tires, and pit rails with baked vertex AO and 3-tier LODs; live Tier-1 PBR ↔ Tier-0 Blockout and Low/Medium/High quality tiers with strictly invariant Jolt colliders.
3. **Milestone 3 — Verified MuJoCo `4.1.0` Soft-Contact Benches, Parametric RL Training/Import Seam & GitHub Pages CI:**
   - Three verified MJCF benches (`tire_acquisition_bench`, `plush_obstacle_contact_bench`, `drivetrain_traction_curb_bench`) wired to active `RobotConfig`, Python `verify_mjcf.py`, calibrated analytical fallback, self-hosted lazy `@mujoco/mujoco@4.1.0` WASM Worker, `train_modular_rl.py` domain-randomized CEM trainer (`robot-config/1` → `rl-policy/1` round-trip verified into browser), full 3-pass Playwright E2E verifier, GitHub Actions CI + GitHub Pages deployment, `README.md` top showcase update, and `node tools/check-all.js` (49/49) green confirmation.

---

## 6. Decisions Made & What Is Left to the Builder

### Owner Direction
- **Approach A** (Godot 4.7.2 + Jolt + Lazy MuJoCo 4.1.0 WASM + Blender PBR/AO/LOD) selected.
- Optimize for a **realistic, flexible, fabrication-ready modular simulator** where teammates can swap parts and re-simulate, train realistic RL policies for their customized robot prior to real-world polishing, inspect exploded assembly for building, and immediately show it off on desktop or iPhone via GitHub Pages.

### Engineering Calls Made (Please Check While Reading)
1. **Branch & GitHub Pages strategy:** Keep `origin/main` untouched as the instant revert baseline and leave the uncommitted Nov 16 RL-v2 edits on `ai-orchestration` untouched/unharmed (working on a clean `arena-sim-godot` branch from `ai-orchestration` `HEAD` `b29f20a`); deploy GitHub Pages from `arena-sim-godot` (plus `main` and `workflow_dispatch`) so you have a live URL right away for the club.
2. **Physics authority & movable plush default:** Jolt `RigidBody3D` is the sole 3D physics authority; plush vehicle obstacles default to movable lightweight `RigidBody3D` bodies (`~0.20 kg`, realistic fabric friction) so unavoidable guide-size tight-corridor contacts realistically deflect plush with drag/yaw disturbance and logged penalties—plus a live **Movable Plush ↔ Rigid Blocker** toggle.
3. **Physical pit-box tire exchange default + timed parity toggle:** Both Autonomous and Manual Teleop support real physical Jolt fork + 54 mm gate drop/pickup and Lap-3 retention (scored with exact GM2 V3 split credit: `+25/+12` drop, `+40/+20` pickup revoked on drop, `165 s` bonus, `178 s` auto-stop), alongside a one-click **Timed Exchange (`MissionSim` parity)** toggle (`8.0 s`, `+65`) for benchmarking against Python runs.
4. **Working-tree-only RL & experimental worlds:** `sync_repo_data.py --check --offline` reads only checked-out working-tree files—syncing both `derived/rl-v2` and `derived/rl-v3/world-ccw-line-sq-adv-align` with explicit training-world labels, plus live import of custom `rl-policy/1` JSON trained by `arena_sim/tools/train_modular_rl.py`; experimental placeholder worlds (`enf-align`, `adv-small`) implement clean straightaway white-line violation counting and `8.0 × 4.0 in` placeholder toys with prominent non-ruling badges.
5. **Isolation under `arena_sim/` & no voice/LLM bloat:** Keeps `node tools/check-all.js` (49/49) and `tests/folder-breakdown.test.js` completely green and keeps the browser app laser-focused on robotics simulation, modular hardware swapping, exploded assembly, RL training/replay, and MuJoCo soft-contact physics.

### Left to the Builder
- Exact Godot sub-scene `.tscn` node hierarchy, GDScript signal names, and HUD visual theme palette/layout.
- Exact Blender procedural triangle budgets per LOD tier (keeping total `assets/tier1/` `< 5 MB`).
- Exact MJCF solver parameters (`impratio`, `solref`, `solimp`, timestep) tuned for clean deterministic `verify_mjcf.py` nominal and failure-mode sweeps.
- Exact test file splits under `arena_sim/project/tests/test_*.gd` and Playwright screenshot filenames under `arena_sim/dist/web-verify-screenshots/`.
