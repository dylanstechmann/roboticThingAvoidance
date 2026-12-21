# Arena Sim — 3D IEEE SoutheastCon 2027 Stock Car Race Simulator

**Live WebAssembly Simulator:** <https://dylanstechmann.github.io/roboticThingAvoidance/>  
**Historical Single-File Showcase (preserved untouched):** [`share/Showcase-v13.html`](../share/Showcase-v13.html)

> **Personal Hobby, Learning & AI-Assisted Simulation Notice:**  
> `arena_sim/` is an open-source 3D physics, controls, and soft-contact learning simulator for the owner's personal hobby and learning project around the IEEE SoutheastCon 2027 Stock Car Race (hardware matches April 17, 2027). Most software, Blender assets, controllers, RL policies, and verification harnesses were developed with AI assistance across many sessions; all simulator evaluations are **agent-run, synthetic `120 Hz` Jolt, `80 Hz` 2.5D browser surrogate, or MuJoCo `4.1.0` evaluations** and are labeled as such. **Nothing here is physically measured hardware or a competition-qualified robot, and open organizer Q&A items (`QA01`–`QA10`) remain unsettled.** This project is independent of the FAU team's own work.

## Stack & Architecture

- **Engine & 3D Physics:** **Godot 4.7.2-stable** + **Jolt Physics** stepping at a fixed `120 Hz` (`1/120 s`), featuring a continuous-collision 6-DOF robot rig, unmasked Jolt contact reporting (`max_contacts_reported = 64`, `signed_sep <= 1.5 mm`), per-wheel elliptic friction circle with load transfer, persisted asymmetric L/R motor dynamics, and encoder wheelspin slip, force-limited lift/gate stall (`~18–20 N`), dynamic carried-tire front CoM shift, cumulative `mWh` + motor `I²R` winding `ΔT` telemetry, 4-mode `CameraRig`, revision-cached `ImmediateMesh` sensor/path/collider overlays (`SensorOverlay3D`), and physical tire acquisition (`AnimatableBody3D` lifting forks + continuous `54 mm` prismatic retention gate, rail-dependent `compliant_roller_scoop`, active-traction `beveled_wedge_roller_scoop` with gate-coupled top bore finger, or inverted overhead-collar `bore_mandrel_fork` with retractable radial bore-catch shoes — zero pickup welds) over a **12-segment convex compound hollow annulus tire** (`OD 68.18 mm × ID 40.30 mm × H 27.60 mm`, unmeasured default `~78 g` TPU mass & adjustable `mu`, synced live into mid-match Jolt bodies and MuJoCo `4.1.0` benches).
- **Modular Runtime Architecture:** Decomposed `MissionController` (`sim_core/mission/mission_route_planner.gd`, `mission_exchange_sm.gd`, `mission_watchdog.gd`, `mission_telemetry_log.gd`, `mission_rl_policy.gd`, `mission_pico2_loop.gd`, `mission_surrogate_2d.gd`, `mission_sensor_pipeline.gd`), `HardwareBridge` (`sim_core/hardware_bridge_bench.gd`, `sim_core/hardware_bridge_cad.gd`), `HudController` (`scripts/hud/` theme helper, 6 tab presenters, and overlay widgets), and `Main` (`scripts/runtime/` JS bridge, replay/ghost, batch/CEM, export facade, input controller, and procedural audio) preserving public GDScript and `window.__ARENA_SIM__` contracts.
- **Rulebook-Aligned Arena Styling, Pit Fixture & Workshop (GM2 Appendix B & E):** Studio IBL lighting with deterministic procedural PBR textures (painted plywood grain, `1×4` lumber grain, troweled concrete, contact shadows), gray racecourse walls/dividers (`-15/lap` scored separately from black pit perimeter walls per GM2 V3.1 §3.2/§3.6), Start Box and Pit Boxes `#1–#3` (`TARGET #N` → `PARKED #N` at `>75%` parking), configurable **Pit Fixture** (`14 mm Proposed Pit Rails` default at boot vs `0 mm Organizer Bare Floor, No Rails` opt-in), opt-in seeded **GM2 `G02` (`QA09`) carpentry tolerance perturbations** (`0.0 in` nominal at boot vs `±0.5 in` / `±1.0 in`), sculpted Melissa & Doug `#9168`-style rounded plush cars, Lap-3 victory flag, and a dressed robotics lab backdrop (hardware-aware `QualityManager` `"high"` with `4× MSAA` + `4096` shadows on GPU, auto-clamped to `2× MSAA` / `2048` on `SwiftShader`/`llvmpipe`).
- **100% Open-Source Procedural PBR Assets (`arena_sim/assets_pipeline/`):** **Blender 4.0.2** (`bpy`, `bmesh`, `BVHTree`) generates **26 normalized Tier-1 `.glb` modules** (including dedicated `beveled_wedge_scoop` and `bore_mandrel_assembly` bare-floor intake visual modules) + 3 `tagStandard41h12` textures (`1.83 MiB / 5.00 MiB` cap) with 3 explicit LOD tiers (`LOD0_High` default on desktop web) and baked `COLOR_0` vertex ambient occlusion from `arena-catalog.json` and published Pololu `#4754` specs — **zero vendor STEP/STL/F3D imports**.
- **Verified Soft-Contact Benches (`arena_sim/soft_contact/`):** **MuJoCo 4.1.0** runs **5 self-contained MJCF focus benches** (including `flat_floor_tire_acquisition_bench` and `bore_mandrel_fork_bench` for `0 mm` bare-floor hollow-tire acquisition) natively in the browser via a strictly lazy `@mujoco/mujoco@4.1.0` (Apache-2.0) WASM Web Worker (`workerStarted === false` at boot), via an optional loopback-only Python HTTP sidecar (`127.0.0.1` / `localhost` / `::1`), or via a calibrated Kelvin-Voigt analytical fallback.
- **Deduplicated Offline-Capable WebAssembly Delivery:** `export_all.sh` deduplicates `Web_ST` and `Web_MT` into a single shared `./shared/index.pck` (`-1.82 MB`), paired with self-hosted `@mujoco/mujoco@4.1.0` WASM and `coi-serviceworker.js` manifest-hash-keyed offline Cache API precaching (`try/catch`-guarded so blocked-storage browsers stay green, zero external CDN calls).

## Controls & Cameras

| Input / Control | Action |
| --- | --- |
| `1` / `2` / `3` / `4`, `I`, `M` | Switch cameras: **Orbit** (LMB/RMB drag orbit, Shift+LMB or MMB pan, wheel zoom), **Chase**, **Onboard** (front camera mast), **Walk** (`WASD`, `Shift` sprint, `C` crouch, `V` 1P/3P toggle); `I` toggles bottom-right **PiP Onboard FPV** and `M` toggles bottom-left **2D Tactical Minimap** (clickable to focus Orbit camera; both default OFF) |
| Top Pit-Wall Presets | One-tap workflows: **Run Match**, **Swap Parts**, **Exploded**, **Soft Bench**, **Edit Arena**, **Drive** |
| **Replay Scrubber, `Fork Live (K)` & Log Import** (`World & Run` / `Save & RL`) | Scrub `20 Hz` recorded match frames (`0.25x–2x`) over `ReplayTimelineBar` with milestone/contact pins, jump `< Contact` / `Contact >` or `< Event` / `Event >`, press **`K`** (or click **`Fork Live (K)`**) to auto-pin the original run as Reference Ghost and resume live `120 Hz` Jolt physics from that exact checkpoint under a new controller or teleop, export/reimport `arena-sim/replay/1` JSON or canonical `schemas/mission-log-v1.json` JSONL (`tools/replay-log.py` compatible), and exit replay via **Exit Live** (`Esc`) |
| `W` / `A` / `S` / `D`, Arrows, or Gamepad | Drive & steer in **Manual Teleop** (`Drive` preset — keyboard or dual-stick deadzone-filtered HTML5/desktop gamepad), or walk in **Walk** camera |
| `Q` / `E`, `F`, `Space`, `U` | Raise/lower fork lift (`Q`/`E`), toggle `54 mm` retention gate (`F`), brake / E-stop (`Space`), and toggle **procedural telemetry audio** (`U`, zero external audio assets, strictly **muted/OFF at boot**) |
| `B`, `[` / `]` / `R`, `Delete` | Toggle **Build Mode** (`B`); inside Build Mode rotate selected item `±15°` (`[` / `]` / `R`) or delete (`Delete`); outside Build Mode step eval seeds (`[` / `]`) or reset the match (`R`) |
| `P`, `+` / `-`, Top `1x` Chip | Pause / Resume physics (`P`), step sim speed (`+`/`-`), or tap the top Pit-Wall speed chip (`1x → 2x → 4x → 8x → 0.5x`) |
| Mobile / iOS Touch HUD | Auto-enabled on touch devices and iOS Safari (`Web_ST` WASM-SIMD) with non-overlapping D-pad + action pad and optional **Adaptive ST FPS Governor** |

## Obstacle Scale Presets, 8 Ruleset Worlds & Unsettled `QA01`–`QA10` Variants

All 8 ruleset worlds are synced read-only from `software/stockcar/worlds.json` and `derived/organizer-cad-v10/field-v10.json` into `arena_sim/project/data/arena-catalog.json`, alongside additive `qa_variants` and `mechanisms_extended` entries (keeping the 8 synced worlds and sealed `rl_v2` / `rl_v3_primary` weights untouched):

| Obstacle Preset | Dimensions (`L × W × H`) | Basis & Provenance |
| --- | --- | --- |
| `single_plush` *(interactive boot default)* | `~5.0 × 4.2 × 4.0 in` | **Estimated (not caliper-measured)** from GM2 Appendix E field photo (`derived/GM2-V3.1/media/image8.tmp`) and Melissa & Doug `#9168` 4-pack packaging |
| `guide_4pack` | `8.55 × 8.20 × 4.50 in` | Literal Build Guide p. 11 dimensions (matching the 4-pack retail packaging box) |
| `world_default` | Per-world catalog value | Exact legacy study parity (`8.55 × 8.2 × 5.5 in`, or `8.0 × 4.0 × 4.0 in` on `adv-small`) |

| World ID | Ruleset & Geometry | Status |
| --- | --- | --- |
| `world-ccw-line-sq-adv-align` *(default)* | CCW oval, literal checkered lap line (`QA06`), square `10 in` body, advisory lanes | Baseline assumption |
| `world-ccw-gate-sq-adv-align` | CCW oval, route-progress gate lap model (`QA06`), square `10 in` body | Open-QA variant |
| `world-ccw-line-rd-adv-align` | CCW oval, literal checkered lap line, round `10 in` body (`QA01`) | Open-QA variant (`QA01` unsettled) |
| `world-ccw-gate-rd-adv-align` | CCW oval, gate lap model, round `10 in` body (`QA01`) | Open-QA variant (`QA01` unsettled) |
| `world-ccw-line-sq-adv-yaw` | CCW oval, random-yaw plush obstacles (`QA03` worst-feasibility case) | Open-QA variant |
| `world-cw-line-sq-adv-align` | Clockwise (`CW`) lap direction (`QA06`) | Open-QA variant |
| `world-ccw-line-sq-enf-align` | Enforced straightaway white-line lane rule (`QA04`) | **Experimental Placeholder** (not an organizer ruling) |
| `world-ccw-line-sq-adv-small` | Smaller `8.0 × 4.0 × 4.0 in` toy obstacle (`QA03`) | **Experimental Placeholder** (not an organizer ruling) |

Open rules questions **`QA01`–`QA10`** (`derived/qa-pack-v10/QUESTIONS.md`) remain **unsettled draft questions** pending organizer rulings (`QA01` `10×10×3 in` min base vs round/compact chassis, `QA02` AprilTag mount & pre-match settings, `QA03` vehicle footprints/quadrants, `QA04` white-line rules, `QA05` pit openings, `QA06` lap direction/counting, `QA07` pit-box entry & `>75%` check, `QA08` start flag raise/lower & V3.1, `QA09`/`G02` `±1 in` carpentry tolerances & wall thickness, `QA10` team elements/publicity). Selectable variants in **World & Run** let you test assumptions explicitly without treating any unruled option as settled legality:

- **Pit Fixture, Tire Sensitivity & `G02` Carpentry Tolerances:** Toggle `14 mm Pit Rails ON` (boot default) vs `0 mm Bare Floor` (zero pit rails), tune unmeasured tire mass (`60–160 g`, default `~78 g` TPU) and tire-floor `mu` (`0.35–0.90`), and apply opt-in seeded **`G02` (`QA09`) tolerance shifts** (`0.0 in` boot default; `±0.5 in` / `±1.0 in` on physical dividers, spare tire spawn, and AprilTag/Flag posts while the robot's internal CAD map stays nominal).
- **`QA02`/`QA03`/`QA08`/R03 Controls & GM1 §4.7.1 3-Match Qualification Card:** Switch `QA03` quadrant-reading modes (`offsets` | `sixteen_from_wall` | `sixteen_from_divider`), `QA02` AprilTag mount locations (`pit_post` | `east_divider` | `west_wall`), and R03/`QA08` start triggers (`flag_raise` | `flag_lower` | `switch_hold_5s`), and track 3-match sets via the **GM1 §4.7.1 Qualification Card** (best-of-3 + 2nd/3rd score tiebreakers + `G05`/`C03` Yellow/Red Card fouling).
- **Controllers, Analytic EKF, Zero-Oracle Integrity & Perception Realism:**
  - `Classical Planner`, `Sensed Recovery (ToF + Cam)` (unrolled scalar Joseph-form analytic EKF with version-keyed `PackedFloat64Array` barrier-slab raycasts, `< 1e-9` parity, live-3D slipped `encoder_delta` + physical `gate_touch` wiring, `20°` I2C ToF cone minimum-subray matching, anti-flip bounded-covariance yaw recovery, `>68°` oblique ToF grazing dropout, 3-frame `120 Hz` reflectance scuff debounce, EKF-projected multi-ray L-corner-anchored/PCA oriented-OBB `VehicleMap` with high-covariance/wall-margin/cap hygiene and cadence-gated OBB refits, EKF-covariance-inflated dynamic pit & lap replanning, 2D camera wall/plush sightline occlusion, FOV/occlusion-gated zero-oracle onboard-camera blue-tire detector, `37.8 mm` `tagStandard41h12` `cos(incidence)` foreshortening, yaw motion-blur gate, onboard contact/velocity proxies, strict `_world.assigned_box` referee scoring, and complete zero-oracle `EXIT_PIT`/`TO_PIT`/`PARK`/exchange/watchdog separation), `RL CEM (Single Plush 3D-Safe, Synthetic)`, `RL CEM (Compact 8.5" Bidir, Synthetic)`, sealed legacy policies (`rl_v2_policy`, `rl_v3_primary_policy`), `Custom rl-policy/1` & `rl-policy/2` (`18 → H → 2` `tanh` MLP), parity-exact opt-in **Pico 2 `200 Hz` (`5.0 ms` accumulator) `DriveShaper` + PI `WheelSpeedController`** loop fed by slipped encoders with shaper-aware corner braking, and `Manual Teleop`.
  - **Chassis-Scaled `SensorSuite` Geometry & Opt-In Physical Pocket Sensor (`v13`):** `SensorSuite` dynamically scales ToF rays, EKF wall rays, reflectance bar offsets, and `CAMERA_FORWARD_IN` (`3.778 in` on `round_8_5in`, matching `OnboardCameraAnchor`) to stay strictly inside compact chassis shells while leaving `10 × 10 in` origins bit-identical; `_zero_oracle_park_tof_check` derives wall offsets directly from the configured origins and `_world.walls_inner_in`, and adds a zero-oracle stalled-in-box fallback (`>= 0.4 s` at `>= 83%` sensed overlap, `front_tof <= 3.35 in`) for abandoned-tire `PARK` obstructions (`0` false `<75%` parks). An opt-in zero-oracle VL53L4CD carriage-backstop pocket sensor (`has_pocket_sensor` / `--pocket-sensor`) senses any tire in the fork throat during the final camera blind zone without peeking at tire identity.
  - Live **`Zero-Oracle Audit`** badge (`oracle_reads_count == 0` verification) + opt-in **`RL + EKF/ToF Zero-Oracle Mode`** (`sensed_rl_enabled`, feeding `_ekf.get_pose()` + `_vmap.vehicles()` into `build_observation()` with zero-oracle ToF stall recovery, without modifying sealed catalog weights), plus opt-in reflectance scuff jitter/dropout and `25 Hz` 3-subray `20°`-FoV I2C ToF sampling.
- **Browser `80 Hz` (`4×` Substepped `2.5D`) Surrogate, Batch Sweep, Paired-CRN Duel & In-Browser 120 Hz Jolt Verification:** `_step_internal_kinematics()` runs an `80 Hz` (`4×` substepped `2.5D` at `20 Hz` outer controller steps) `RobotDynamics` solver with rigid-barrier sliding impulses, `G02` `dyaw_rad` physical wall/divider separation, 2D friction-damped plush displacement feeding Lap 2/3 replanning, and mechanism/pit-fixture/tire-mass/friction-aligned bare-floor intake checks; with the `pico2_loop` firmware loop enabled the surrogate instead runs `200 Hz` (`10×` substepped `pico2`), so `80 Hz` stays the default. In **World & Run**, run frame-budgeted **Browser Batch Sweeps** & **Paired-CRN A/B Duels** (reusing zero-leak persistent worker controllers), then click **`Verify Selected Seeds in 120 Hz 3D Jolt`** to check selected seeds side-by-side in live `120 Hz` Jolt physics.
- **Reference Ghost, Pit-Wall Sparklines, Minimap, Heatmap & Quick Demos:** Reference Ghost split-delta overlay (OFF at boot), 4-channel rolling `10 Hz` telemetry sparklines, **rotated-OBB `TacticalMinimapPanel`** (rendering rotated obstacles, `sensed_vehicles` under `sensed_rl_enabled`, zero-oracle pit box & `parked` status, `G02` physical divider `dyaw_rad`, and click-to-focus Orbit camera), true 3D-perspective **`FpvReticleOverlay`** (pinhole pitch/roll projection of overhead AprilTag at `9.055 in`), `Contact Heatmap`, synced top-bar preset highlights, dedicated `ReplayBar` status row + non-overlapping `ReplayTimelineBar` playhead needle, auto-fading `#runtime-mode-pill`, and 1-click Quick Showcase Demos with lossless Share URL parameters (`world`, `seed`, `obs`, `ctrl`, `cam`, `noise`, `divider`, `wall_in`, `sensors`, `motor_rpm` [shorthand alias `motor_cal`, an RPM value — not the L/R auto-fit], `pit_fixture` [shorthand alias `pit_rails`], `profile`, `speed`, `g02_tol`, `quadrant` [shorthand alias `quadrant_mode`], `tag_mount`, `start_trigger` [alias `qa08`], `i2c_tof` [alias `i2c`], `scuff`, `sensed_rl` [shorthand alias `rl_obs`], `pico2_loop` [alias `pico2`], `tire_mass_g` [alias `tire_mass`], `tire_mu`; custom-config keys (`chassis_shape`, `chassis_w`, `chassis_l`, `chassis_mass`, `wheel_d`, `mu`, `track_mm`, `k_rpm_l/r`, `db_l/r`, `tau_l/r`, `bus_v`) are accepted too, and Copy Share Link omits `mode` while the current tab's `?mode` is preserved).

## Modular Robot Configurator, R01 Dual Compliance & 3-View CAD Stack-Up

- **Swap Parts (`robot-config/1`) & Calibration Editor:** Quick build profiles (`Baseline 190mm (CAD)`, `Mule Square 202mm`, `Round + Scoop 202mm`, `Bare-Floor Wedge 202mm` opt-in, `Bare-Floor Mandrel 202mm` opt-in, `Compact Round 8.5" (202mm)`) and modular chassis (`square_10in`, `round_10in`, `round_8_5in`, `square_8_5in`, `custom`), gearmotors, wheels, pickup mechanisms (`fork_and_54mm_gate`, `compliant_roller_scoop` [needs `14 mm` pit rail], `beveled_wedge_roller_scoop` [bare-floor OK], `bore_mandrel_fork` [bare-floor OK], `none_race_only`), and sensor suites; plus **Workbench Calibration Overrides (E02/E03)**, one-click **`Download E02 (.jsonl)`** / **`Download E03 (.jsonl)`**, and **`Auto-Fit L/R Motors`** (in-app least-squares solver matching `tools/bench/fit_motor.py`), persisting asymmetric L/R `motor-calibration/v1` (`k_rpm_per_duty_l/r`, `deadband_duty_l/r`, `tau_s_l/r`) end-to-end across `RobotDynamics`, the `200 Hz` firmware loop, Pico 2 exports, and Save/Vault state.
- **Honest GM1 V3 `R01` Dual Compliance Gates & `16 mm vs 22 mm` D-Shaft Check:**
  - `sizing_box_pass` (`<= 10.0 in` legacy envelope check) is preserved for backward compatibility alongside additive GM1 V3 **`R01` dual gates**:
    - `r01_max_start_cube_12in_pass`: checks that the full preloaded robot (including preloaded Red Tire front overhang `+1.34 in`, front retention gate, and stowed victory flag) fits inside the **`12 × 12 × 12 in` Start Cube**.
    - `r01_min_base_10x10x3_status`: checks the **`10 × 10 × 3 in` minimum lower base** wording in GM1 V3 R01 (`PASS` for `square_10in`, `QA01_ROUND_10IN` for `round_10in`, and **`QA01_COMPACT_STUDY`** for `round_8_5in`). **`round_8_5in` is strictly a `QA01`-contingent compact design study — not settled rulebook legality.**
    - `d_shaft_conflict_note` / `motor_hub_conflict`: flags the **`16 mm` (published Pololu `#4754`) vs `22 mm` (historical STEP)** D-shaft length hub-engagement conflict on narrow track widths (`>= 8.0 mm` inboard motor-body gap requires widening track to `>= 190.4 mm`, e.g. `202 mm`).
- **3-View Parametric CAD Deck Blueprint & Export Packs:**
  - **`DeckBlueprintPanel`** supports **`[Top X-Y | Side X-Z | Axle Y-Z]`** views with click-to-measure clearances (`40.0 mm` axle height, `28.6 mm` deck top / `23.6 mm` under-deck bottom vs `25.4 mm` `1×1` and `38.1 mm` `1×2` divider **straddle-rub warnings**, `14 mm` pit-rail clearance, `6.905 mm` rear caster riser, `16 mm vs 22 mm` D-shaft hub engagement, and CoM tipping cone) with zero overflow on `1280×720` desktop and `430×932` mobile portrait.
  - **9-File Browser Fabrication Pack (`.zip`):** Unchanged 9-file PKZIP contract (`deck.stl`, `rear_caster_riser.stl`, `scoop_mount_bracket.stl`, `deck_drill_template.svg`, `pico2_wiring_pinout.svg`, `deck_2d.dxf`, `compact_deck_fit_report.json`, `config_sim_export.py`, `pico2_bench_checklist.md`), with `compact_deck_fit_report.json` and `pico2_bench_checklist.md` emitting the same GM1 V3 `R01` dual gates (`r01-max-start-cube-12in`, `r01.min_base_10x10x3_status`) and `16 mm vs 22 mm` `d_shaft` checks as `RobotConfig.evaluate_gates()` and the Python CLI exporter.
  - **Dedicated Pico 2 Flash Bundle (`.zip`), Additive Firmware Stack (`v15`–`v20`), Pre-Flash Staging/Replay CLI, Virtual Bench Preflight & Direct E02 JSONL Auto-Fit:** Exports byte-exact `RobotConfig`-aware **`RT10`** binary routes (derived from active motor/wheel/grip limits and pit-entry corners: `routes/enter.rt`, `routes/lap.rt`, `routes/to_pit_1..3.rt`, `routes/exit_pit_1..3.rt`), `field_tables_sim_export.py`, `config_sim_export.py`, and opt-in MicroPython-lint-clean `rl_policy_sim_export.py` (toggled via the `Include Active RL Policy (rl_policy_sim_export.py)` checkbox in `Save & RL` with live `10`-vs-`11` file readout, or `window.__ARENA_SIM__.exportPico2FlashBundleZipBase64(includeRlPolicy)`, default `false` preserving the 10-entry ZIP contract; verified `< 1e-6` live Godot↔`mission_v2.eval_rl_policy_v2` parity) directly consumable by read-only `firmware/pico2/route_store.py`, `mission_driver.py`, and `estimator.py`, as well as the sealed-manifest-safe additive MicroPython stack: `firmware/pico2/main_v2.py` (idle-on-boot, E-stop/preflight-gated REPL entrypoint unifying `preflight()`, `bench()`, `floor()`, and `mission(mode="route"|"rl")` without touching sealed Nov 6 `main.py`), `firmware/pico2/runner_cal.py` (`CalibratedRunner` with asymmetric L/R `motor-calibration/v1` + 16-bit PWM quantization matching `MissionPico2Loop` to `< 1e-4`), `firmware/pico2/estimator_v2.py` (`EstimatorBoardV2` with analytic ToF Jacobians, Joseph-form `float32`-SPD covariance, contact-heading immunity, exterior-corner grazing rejection, and bounded ToF yaw recovery matching `EkfEstimator` to `< 1e-4`), `firmware/pico2/mission_v2.py` (`RouteTrackerV2`, closed-loop **`RlPolicyTrackerV2`** building the exact 18-dim `MissionController.build_observation()` vector from onboard EKF/ToF/encoder/supervisor state, `MissionSupervisorV2`, `MissionLogV2`, `eval_rl_policy_v2`, and `MissionSessionV2(..., rl_policy=None)`), and `firmware/pico2/preflight_v2.py` (additive E-stop-gated bench bring-up verifier supporting `PicoHal`/`FakeHal` methods and mirrored in-simulator via **`Run Bench Preflight`** with structured `BUS`/`ESTOP`/`MOTORS`/`TOF`/`ROUTES`/`RL` badges in `Swap Parts`, `get_diagnostics().virtual_preflight`, and `window.__ARENA_SIM__.runVirtualBenchPreflight()`; synthetic simulation/host verification only — not flashed on physical hardware). Verify and stage any exported Flash Bundle ZIP before flashing with `python3 -B arena_sim/tools/pico2_bundle_cli.py --bundle pico2_flash_bundle.zip --verify-godot-replay --stage-dir /tmp/pico2_stage` (pure-stdlib full-directory MicroPython lint, isolated `FakeHal` `main_v2` dry-run emitting `pico2-bundle-verify/1` JSON & `mission-log-v1` JSONL, live headless Godot `MatchReplay.import_mission_log_jsonl()` round-trip check, and read-only flash staging with zero-host-path SHA-256 `pico2-flash-stage/1` `flash_manifest.json` + `mpremote`/`main_v2` quick-start commands). Also includes Virtual E02/E03 (`1 m` straight & `360°` spin) `.jsonl` downloads, direct raw Pico 2 E02 `telemetry-v1` `.jsonl` auto-fit import via `Save & RL` → **`Import Bench JSON`** or `window.__ARENA_SIM__.importE02TelemetryJsonl(jsonlText)` (displaying L/R asymmetry `%` & deadband in `HudPartsTab`), and `arena_sim/tools/compare_bench_telemetry.py` (`bench-telemetry-compare/1` + `caliper-bench/1` JSON verified in live Godot `HardwareBridge.parse_caliper_or_bench_json()`).
- **Pure-Python 8-File Printable Fabrication Pack (`arena_sim/tools/export_compact_deck.py`):**

```bash
# Default compact 8.5" study preset (QA01-contingent, 202 mm track)
python3 -B arena_sim/tools/export_compact_deck.py --out-dir /tmp/compact_deck_8_5in
# GM1 V3 R01-compliant 10" x 10" bare-floor bore-mandrel preset (202 mm track)
python3 -B arena_sim/tools/export_compact_deck.py --preset square_10in_bare_floor --out-dir /tmp/square_10in_deck
# Optional: pass an exported robot-config/1 JSON and --step (requires cadquery)
python3 -B arena_sim/tools/export_compact_deck.py --config robot-config.json --out-dir /tmp/custom_deck
```

## Build Mode, Persistence, Browser CEM & Workspace Vault

- **Edit Arena (Build Mode):** Place, drag, `Tab` / `Shift+Tab` selection cycling, Arrow-key precision nudge (`0.5 in` / `Shift+Arrow` `0.1 in`), duplicate (`Ctrl+D`), rotate, bulk-resize (**Apply All**), or delete obstacles/posts/rails with corridor squeeze warnings and 32-step Undo/Redo.
- **Option Changes vs. Layout Resets:** `set_pit_fixture_enabled` and `set_g02_tolerance_in` (including quick-profile and `pit_fixture`/`pit_rails`/`g02_tol` share-URL aliases) mutate the live `RulesetWorld` and rebuild arena, robot, and mission state in place on an actual value change. Build Mode item IDs, kinds, poses, yaws, and the 32-step undo/redo stack survive that rebuild, while the match resets to the start like other run options; repeating the current value is a true no-op that leaves the match, layout, and undo untouched. Explicit `set_world` (including `world`/`seed` aliases), divider, wall-thickness, and obstacle changes still regenerate the `ArenaLayoutModel` and clear undo; the UI preset selector (`apply_preset`) only changes mode, drawer, and camera, so the live layout and undo/redo history survive it. Explicit custom `pit_rail` items survive fixture toggles; only the three default pit-rail pairs follow `pit_fixture_enabled`.
- **Live RL Inspector, Antithetic Mirror-Symmetric Browser CEM & Opt-In Browser Vault (`Save & RL` tab):**
  - Inspect all 18 normalized observations and top-3 driving features — including exact **analytical MLP Jacobian sensitivities** `(∂a_k / ∂x_i) * x_i` and hidden neuron bars for `rl-policy/2`.
  - Train `rl-policy/1` (default) or opt-in `rl-policy/2` (`18 → 4 → 2` `tanh` MLP) in the browser using `BrowserCemTrainer`'s **8/10-weight mirror-symmetric differential-drive subspace**, **antithetic `mean ± eps` candidate pairing**, straightaway `enforced` lane-violation penalties, optional `CCW + CW` co-training, noise domain randomization (`nominal` + `bench_conservative` + `harsh_floor`), the opt-in **`sensed_pico2_g02`** preset (`Sensed + Pico2 200 Hz + G02 ±1"`), and a dual-series `CemFitnessChartPanel` plotting raw `0..390` GM2 score alongside shaped fitness.
  - Save/restore workspace snapshots (`CEM` snapshots, Run Ledger rows, caliper JSONs) into browser `localStorage` via `try/catch`-guarded **`Restore Saved Workspace`** / **`Clear Saved Browser Data`** buttons — strictly **opt-in** so boot defaults stay clean and storage-blocked browsers (`SecurityError`) stay error-free.

## MuJoCo 4.1.0 Soft-Contact Focus Benches

Open **Soft Bench** to inspect elastomer and drivetrain contact phenomena in MuJoCo `4.1.0` WASM (or local sidecar / analytical fallback) with the **2D Soft-Contact Physics Cross-Section Visualizer**:

| Bench ID | Focus | Nominal | Overload Alarms |
| --- | --- | --- | --- |
| `tire_acquisition_bench` | Dual inner tines in `52 mm` pit rails + `54 mm` retention gate | `8 N` lift, `4 N` gate, `0 mm` offset → `+54.3 mm` lift | `mujoco_lift_stall`, `mujoco_gate_pinch_jam`, `mujoco_tire_drop` |
| `plush_obstacle_contact_bench` | `10 in` bumper vs deformable `0.20 kg` plush in `22.5 in` corridor | `0.25 m/s` nudge → smooth deflection (`~2.0 N` peak) | `mujoco_plush_wedge_stall` (`~88.5 N` peak at `1.0 m/s`, `45 mm` offset) |
| `drivetrain_traction_curb_bench` | 6-DOF Pololu `#4754` drivetrain + adjustable `1 in` divider curb | `0.30 m/s`, `mu = 0.35` → `slip <= 0.11`, `tip < 2 deg` | `mujoco_wheel_slip_limit`, `mujoco_chassis_tip_risk` |
| `flat_floor_tire_acquisition_bench` | `0 mm` bare-floor beveled-wedge scoop + bore/gate vs `0.078 kg` hollow annulus tire | `0.22 m/s`, `8 N` lift, `4 N` gate, `mu = 0.65` | `mujoco_tire_push_away`, `mujoco_scoop_floor_bind`, `mujoco_lift_stall`, `mujoco_gate_pinch_jam` |
| `bore_mandrel_fork_bench` | `0 mm` bare-floor inverted overhead collar + tapered mandrel + 3 radial elastomer shoes vs `0.078 kg` hollow annulus tire | `8 N` lift, `2.8 N/shoe` radial expand, `0 mm` offset → `+78.2 mm` lift | `mujoco_mandrel_bore_miss`, `mujoco_shoe_overclamp_jam`, `mujoco_lift_stall`, `mujoco_tire_drop` |

## Parametric Modular RL Trainer (`arena_sim/tools/train_modular_rl.py`)

```bash
uv run --no-project --python 3.12 python -B arena_sim/tools/train_modular_rl.py \
  --config robot-config.json --out policy.json \
  --world world-ccw-line-sq-adv-align --obstacle-preset single_plush \
  --train-seeds 0,1,2,3,4,5 --generations 35 --population 32 \
  --max-steps 2200 --workers 8 --seed 20261205 --emit-mjcf robot.xml
```

Optional flags: `--arch linear|mlp --hidden-dim <H>` (`rl-policy/1` linear or `rl-policy/2` `tanh` MLP), `--init-policy <path> --init-std <float>` (warm-start from an existing compatible policy), `--mix-regimes` (balanced nominal + `200 Hz` `pico2` + `G02` Pareto objective with completion-speed bonus & worst-regime floor), `--speed-bonus-scale <0..5>` (default `0.25`, opt-in completion-speed weight for speed-vs-robustness Pareto sweeps), `--curriculum` (automated 3-stage nominal → `+pico2` → `+G02` curriculum), `--also-worlds <w1,w2>` / `--bidirectional` (multi-world CCW+CW co-training), `--ego-symmetric` (8-weight left/right differential-drive mirror symmetry), `--sensed-mode` (zero-oracle EKF pose drift + ToF `VehicleMap` near-face latency + sensed contact proxy), `--pico2-loop` (`200 Hz` `DriveShaper` + quantized x1 encoder PI loop in series), `--g02-tolerance-in <0..2>` (physical divider & pit-goal `G02` shift against nominal EKF map), `--pit-rail-height-mm <0..25>` (`0.0` bare floor vs `14.0` pit rails), and `--workers <N>` (deterministic parallel candidate evaluation). For GPU-accelerated large-population batches on Google Colab (`L4`/`T4` CUDA with Triton kernel fusion) or vectorized NumPy CPU runs, use `arena_sim/tools/colab_rl_trainer.py` (emits identical `validate_policy_payload()`-checked `rl-policy/1` & `rl-policy/2` JSONs).

## Headless `120 Hz` Jolt Sweeps & Virtual E04 DOE (`arena_sim/tools/benchmark_suite.py`)

`benchmark_suite.py` wraps `live_mission_sweep.gd` using deterministic single-thread Jolt (`worker_pool/max_threads=1` in `project.godot`), `physics_only` mode (skipping non-physics visuals/overlays/replay), cached nominal/physical barriers, single-pass ToF scans, unrolled scalar Joseph-form EKF updates, zero-leak persistent controller reuse, warm multi-seed `--seeds=...` batching, and 1-CPU-per-worker core pinning (`--pin-cores=single` default; `auto` and explicit CPU lists also supported) to avoid parallel Jolt thread contention. It also supports full stress and diagnostic CLI flags (`--pit-fixture`, `--tire-mass-g`, `--tire-mu`, `--g02-tol`, `--quadrant`, `--tag-mount`, `--start-trigger`, `--realistic-i2c-tof`, `--reflectance-scuff`, `--sensed-rl`, `--pico2-loop`, `--pocket-sensor`, `--trace-exchange`):

```bash
# Warm-batched parallel benchmark with contact-hotspot tracing & JSON report
python3 -B arena_sim/tools/benchmark_suite.py \
  --world world-ccw-line-sq-adv-align --obstacle-preset single_plush \
  --mode classical --seeds 100-109 --track-mm 202.0 \
  --trace-contacts --workers 4 --json-out /tmp/bench.json

# Virtual E04 50-run Tire-Handling DOE (14 mm Rails vs 0 mm Bare Floor, tools/analyze_e04_v10.py compatible)
python3 -B arena_sim/tools/benchmark_suite.py --e04-doe --e04-csv-out /tmp/e04_sim_doe.csv
python3 -I tools/analyze_e04_v10.py /tmp/e04_sim_doe.csv
```

### Agent-Run Synthetic `120 Hz` Jolt Evaluation Notes (`v13`, Deterministic `max_threads=1` Zero-Oracle Physics)

All benchmark rows below are **agent-run synthetic `120 Hz` Jolt simulations** on reserved evaluation seeds (`100..119`, unless noted), not physical hardware measurements. In `v12` Wave 0, closing remaining zero-oracle leaks (EKF-projected `VehicleMap`, onboard contact/velocity proxies, strict `_world.assigned_box` referee scoring) and wiring real live-3D slipped `encoder_delta` + `gate_touch` + fixed reverse wheelspin sign into the 3D EKF made the baseline substantially harder (shown transparently below as **post-Wave-0 baseline → `v12`/`v13`** paired-CRN deltas across identical seeds `100..119`). In `v13`, setting `worker_pool/max_threads=1` achieves cross-platform bitwise Jolt determinism (verified across 3× G02 and 2× 200-trial E04 repeats), enforces phase-gated sustained-carry referee scoring (`0` post-bailout phantom `+40` pickups), fixes `beveled_wedge_roller_scoop` rail lift + intake proxy vertical coupling, adds zero-oracle stalled-box `PARK` tolerance, adds opt-in `--pocket-sensor` + compact sensor scaling, and closes all remaining `19/20` stress cells (`enf-align 190 mm`, `guide_4pack 202 mm`, `QA02 west_wall` CW `202 mm`, and `--pico2-loop 190/202 mm`) to **`20/20 DONE`, `0 LV`**. Compact `round_8_5in` (`8.5 in`) and `round_10in` studies remain strictly **`QA01`-contingent** pending organizer rules rulings, while the `10 × 10 in` baseline passes the `10 × 10 × 3 in` minimum lower base check (`PASS`).

#### `190 mm` Default Track Width (`square_10in` / `round_8_5in` Catalog Baselines)

| World, Obstacle Preset, Mechanism & Controller (`190 mm`) | Seeds | Post-W0 → `v13` `DONE` | Physical Exch | Mean Score | Notes |
| --- | ---: | ---: | ---: | ---: | --- |
| `ccw-line-sq-adv-align` · `single_plush` · `fork_54mm` (`classical` / `sensed_recovery`) | `100–119` (20 ea) | `20/20` / `20/20` | `20/20` / `20/20` | `320.8` / `298.5` | `10×10` catalog baseline (`R01` `PASS`); `v11`/`v12` baseline retained for nominal reference |
| `enf-align` (`enforced` lanes) · `fork_54mm` (`sensed_recovery`, zero oracle) | `100–119` (20) | `12/20` → **`20/20`** | **`20/20`** (was `11/20`) | **`303.0/390`** (was `266.9`) | `v13` deterministic `max_threads=1`: enforced rules untouched; **`0 LV`** (was `9 LV`), `0` false `<75%` parks (`min 84%`), `11/20` `Rec=0`, `89.4 s` avg |
| `cw-align` (`CW`) · `fork_54mm` (`sensed_recovery`, zero oracle) | `100–119` (20) | `18/20` → **`20/20`** | **`20/20`** (was `18/20`) | **`291.5/390`** | `v13` deterministic `max_threads=1`: `19/20` `Rec=0`, `0` tip-overs, `0 LV`, `0` false parks (`min 84%`), `76.2 s` avg |
| `ccw-line-sq-adv-align` · `--pico2-loop` (`200 Hz` `DriveShaper` + PI, zero oracle) | `100–119` (20) | `11/20` → **`20/20`** | **`20/20`** | **`296.0/390`** (was `277.6`) | `v13` deterministic `max_threads=1`: `firmware/pico2/` gains untouched; `12/20` `Rec=0`, `0 LV`, `0` false parks (`min 84%`), `88.8 s` avg |
| `ccw-line-sq-adv-align` · `single_plush` · `rl_single_plush_policy` (oracle / `--sensed-rl`) | `100–119` (20 ea) | `20/20` / `20/20` | `20/20` / `20/20` | `324.5` / `302.5` | CEM trained on disjoint seeds `0..5` (`catalog_sha256` `df898542...`); `v12` `--sensed-rl` `100–109`: `10/10 DONE & Exch`, `0` false parks (`315.0/390`) |
| `ccw-line-sq-adv-align` · `single_plush` · `round_8_5in` (`--sensed-rl` `rl_compact_8_5_policy`) | `100–119` (20) | `20/20` | `20/20` | `373.8/390` | **`QA01`-contingent** compact study (`v13` scaled `<= 4.25 in` sensor origins: `20/20 Rec=0`, `0 LV`, `min 94%`, `65.5 s` avg) |
| Sealed legacy 2D catalog policies `rl_v2_policy` / `rl_v3_primary_policy` (oracle) | `100–104` (5 ea) | `0/5` / `0/5` | `0/5` / `0/5` | `10.0` / `10.0` | Honest legacy negative result: stall at pre-flag `WAIT_START` (`auto_stop` `178.2 s`) due to reverse-spin/transfer delta |

#### `202 mm` Track Width (`>= 190.4 mm` Pololu `#4754` Motor-Gap Compliance & `v13` Zero-Oracle Stress Matrix)

| World, Obstacle Preset, Mechanism & Controller (`202 mm`) | Seeds | Post-W0 → `v13` `DONE` | Physical Exch | Mean Score | Notes |
| --- | ---: | ---: | ---: | ---: | --- |
| `ccw-line-sq-adv-align` · `single_plush` · `round_8_5in` + `roller_scoop` (`sensed_recovery`, zero oracle) | `100–119` (20) | `20/20` | `20/20` | `373.8/390` | **`QA01`-contingent** compact study (`v13` scaled `<= 4.25 in` origins: `20/20 Rec=0`, `0 LV`, `min 94%`, `80.7 s` avg) |
| `bench_conservative + I2C + Scuff` (`fork_54mm`, `sensed_recovery`, `14 mm` rails) | `100–119` (20) | `13/20` → **`20/20`** | **`20/20`** (was `18/20`) | **`292.5/390`** (was `246.9`) | `v13` deterministic `max_threads=1`: `18/20` `Rec=0`, `0 LV`, `0` false parks (`min 85%`), `99.6 s` avg |
| `harsh_floor + I2C + Scuff + QA08 flag_lower` (`fork_54mm`, `sensed_recovery`) | `100–119` (20) | `13/20` → **`20/20`** | **`20/20`** (was `19/20`) | **`280.2/390`** (was `256.8`) | `v13` deterministic `max_threads=1`: `10/20` `Rec=0`, `0 LV`, `0` false `<75%` parks (`min 84%`), `128.3 s` avg |
| `harsh_floor` only (`fork_54mm`, `sensed_recovery`, zero oracle) | `100–119` (20) | `12/20` → **`20/20`** | **`20/20`** (was `17/20`) | **`294.8/390`** (was `245.2`) | `v13` deterministic `max_threads=1`: `0 LV`, `0` false parks (`min 83%`), `135.7 s` avg |
| `guide_4pack` (`8.55×8.2 in`) · `fork_54mm` (`sensed_recovery`, zero oracle) | `100–119` (20) | `6/20` → **`20/20`** | **`20/20`** (was `14/20`) | **`279.5/390`** (was `205.2`) | `v13` deterministic `max_threads=1`: `10/20` `Rec=0`, `0 LV`, `0` false parks (`min 84%`), `99.0 s` avg |
| `enf-align` (`enforced` lanes) · `fork_54mm` (`sensed_recovery`, zero oracle) | `100–119` (20) | `12/20` → **`20/20`** | **`20/20`** (was `16/20`) | **`304.8/390`** (was `268.2`) | `v13` deterministic `max_threads=1`: enforced rules untouched; **`0 LV`** (was `6 LV`), `12/20` `Rec=0`, `0` false parks (`min 84%`), `93.8 s` avg |
| `cw-align` (`CW`) · `fork_54mm` (`sensed_recovery`, zero oracle) | `100–119` (20) | `18/20` → **`20/20`** | **`20/20`** | **`302.0/390`** (was `299.8`) | `v13` deterministic `max_threads=1`: `19/20` `Rec=0`, `0` tip-overs, `0 LV`, `0` false parks (`min 84%`), `77.3 s` avg |
| `QA02 west_wall` (`--tag-mount=west_wall`, CCW / CW) · `fork_54mm` (`sensed_recovery`) | `100–119` (20 ea) | `18/20` → **`20/20`** / **`20/20`** | **`20/20`** / **`20/20`** | **`305.2`** / **`304.5`** | `v13` deterministic `max_threads=1`: **`100%` true-box parks** (`0` wrong-box parks), `20/20` / `19/20` `Rec=0`, `0 LV`, `0` false parks (`min 84%`), `79.5 s` / `77.5 s` avg |
| `0 mm` Bare Floor (`--pit-fixture=false`, `G02 ±1.0 in`) · `bore_mandrel_fork` (`sensed_recovery`) | `100–119` (20) | `11/20` → **`20/20`** | **`20/20`** (was `19/20`) | **`297.0/390`** (was `275.1`) | `v13` deterministic `max_threads=1`: `18/20` `Rec=0`, `0 LV`, `0` false parks (`min 83%`), `84.4 s` avg |
| `ccw-line-sq-adv-align` · `--pico2-loop` (`200 Hz` `DriveShaper` + PI, zero oracle) | `100–119` (20) | `11/20` → **`20/20`** | **`20/20`** (was `18/20`) | **`292.2/390`** (was `264.4`) | `v13` deterministic `max_threads=1`: `firmware/pico2/` gains untouched; `12/20` `Rec=0`, `0 LV`, `0` false parks (`min 84%`), `90.4 s` avg |
| `14 mm` Fixed Rails (`G02 ±1.0 in`) · `beveled_wedge` (`100–119` / `120–124`) vs `fork_54mm` (`100–119` / `120–149`) | `20` / `5` vs `20` / `30` | **`20/20`** / **`5/5`** vs `20/20` / `29/30` | **`20/20`** / **`5/5`** vs `8/20` / `13/30` | **`306.8`** / **`314.0`** vs `277.4` / `272.2` | `v13` deterministic (`0` post-bailout phantom credits, `0` false parks): `beveled_wedge` `25/25` real rail pickups (`20/20` bare floor too); opt-in `--pocket-sensor` lifts `fork_54mm` to **`20/20` reserved (`271.6`, `8/20` phys)** and **`30/30` dev (`278.2`, `14/30` phys)**, confirming rail binding under `±1.0 in` unmapped shifts remains a mechanical `fork_54mm` limit |

**Agent-Run `200`-Trial `120 Hz` Jolt Virtual E04 DOE (`v13` Deterministic `max_threads=1`, `2×` Bit-Identical CSV, `tools/analyze_e04_v10.py`, `ground_max = 6.0 mm`) & Hot-Path / CRN Notes:**
- `beveled_wedge_roller_scoop` (`0 mm` bare floor): **`50/50`** acquire, **`50/50`** retain, **`50/50`** release (`50/50` bailout clean, `Cell >= 4/5 = YES`, strict `20/20` release gate = **`PASS`**, `e04_pass=True`).
- `bore_mandrel_fork` (`0 mm` bare floor): **`50/50`** acquire, **`50/50`** retain, **`50/50`** release (`50/50` bailout clean, `Cell >= 4/5 = YES`, strict `20/20` release gate = **`PASS`**, `e04_pass=True`).
- `fork_and_54mm_gate` (`14 mm` pit rails negative control): `31/50` acquire, `31/31` retain, `24/31` release (`50/50` bailout clean, `Cell >= 4/5 = NO`, `e04_pass=False` — lateral/yaw corner offsets bind on rails).
- `fork_and_54mm_gate` (`0 mm` bare-floor negative control): `9/50` acquire, `9/9` retain, `3/9` release (`50/50` bailout clean, `Cell >= 4/5 = NO`, `e04_pass=False` — bare forks without pit rails push/lose the hollow tire).
- **`v12` Pure-GDScript Hot-Path Speedup & `fast_eval_mode` CRN Parity:** Wave 1 Track 1A (version-keyed `PackedFloat64Array` barrier slabs, zero-alloc raycasts, `include_plush_targets=false` at runtime, single-pass `VehicleMap` cache, `physics_only` snapshot slimming) verified `5/5` bit-identical (`0`-diff) on seeds `100–104`; adding Track 1B (cadence-gated OBB refit `< 40 ms`) cut single-seed wall time by **`41.4%`** (`54.52 s → 31.95 s`) and 5-worker wall time by **`51.4%`** (`64.17 s → 31.18 s`) while preserving **`20/20` bitwise-identical** `fast_eval_mode` CRN parity.

#### Wave `v15` Track 4 Synthetic `120 Hz` Jolt RL A/B Benchmark (`--sensed-mode --pico2-loop --g02-tolerance-in 1.0`, Seeds `100–119`)

Agent-run paired-CRN comparison in deterministic `120 Hz` Jolt (`worker_pool/max_threads=1`, `--pin-cores=single`, held-out seeds `100–119`, `single_plush`, `--sensed-rl`) comparing the unchanged bundled policies (`rl_single_plush_cem.json`, `rl_compact_8_5_cem.json`) against an ego-symmetric 8-weight policy trained from scratch on disjoint seeds `0..5` with `--sensed-mode --pico2-loop --g02-tolerance-in 1.0 --ego-symmetric --bidirectional` (`28 gen × 24 pop`):

| Chassis & Regime (`100–119`, `0 LV` across all rows) | Bundled Policy (`DONE` / `Exch` / `Mean` / `P390` / `Avg t`) | Track 4 Ego-Sym Policy (`DONE` / `Exch` / `Mean` / `P390` / `Avg t`) | Paired-CRN Delta |
| --- | --- | --- | --- |
| `round_8_5in` (`190 mm`, `QA01`-contingent) · `--sensed-rl` | `20/20` / `20/20` / `372.5` / `9` / `65.5 s` | **`20/20` / `20/20` / `372.5` / `12` / `103.7 s`** | `=DONE`, `=Score`, **`+3` `390/390`**, slower (`+38.2 s`) |
| `round_8_5in` (`190 mm`, `QA01`-contingent) · `--sensed-rl --pico2-loop` | `2/20` / `8/20` / `86.0` / `0` / `83.6 s` | **`20/20` / `19/20` / `352.8` / `6` / `112.2 s`** | **`+18/20 DONE`, `+11/20 Exch`, `+266.8 pts`, `+6` `390/390`** |
| `round_8_5in` (`190 mm`, `QA01`-contingent) · `--sensed-rl --g02-tol 1.0` | `17/20` / `15/20` / `326.2` / `6` / `74.1 s` | **`18/20` / `14/20` / `332.2` / `4` / `113.7 s`** | **`+1/20 DONE`, `+6.0 pts`** |
| `round_8_5in` (`190 mm`, `QA01`-contingent) · `--sensed-rl --pico2-loop --g02-tol 1.0` | `4/20` / `6/20` / `112.0` / `0` / `90.7 s` | **`18/20` / `16/20` / `322.4` / `4` / `118.9 s`** | **`+14/20 DONE`, `+10/20 Exch`, `+210.4 pts`, `+4` `390/390`** |
| `square_10in` (`202 mm`, `fork_54mm`) · `--sensed-rl` | `20/20` / `20/20` / `308.8` / `0` / `64.4 s` | `20/20` / `20/20` / `304.2` / `0` / `105.3 s` | `=DONE`, `-4.6 pts`, slower (`+40.9 s`) |
| `square_10in` (`202 mm`, `fork_54mm`) · `--sensed-rl --pico2-loop` | `16/20` / `13/20` / `237.6` / `0` / `120.6 s` | **`19/20` / `19/20` / `289.2` / `0` / `115.0 s`** | **`+3/20 DONE`, `+6/20 Exch`, `+51.6 pts`** |
| `square_10in` (`202 mm`, `fork_54mm`) · `--sensed-rl --g02-tol 1.0` | `20/20` / `11/20` / `275.2` / `0` / `74.8 s` | **`20/20` / `10/20` / `276.0` / `0` / `116.2 s`** | `=DONE`, `+0.8 pts` |
| `square_10in` (`202 mm`, `fork_54mm`) · `--sensed-rl --pico2-loop --g02-tol 1.0` | `17/20` / `12/20` / `229.1` / `0` / `118.7 s` | `16/20` / `12/20` / **`253.1`** / `0` / `120.2 s` | `-1/20 DONE`, **`+24.0 pts`** (`Rec=0`: `0 → 3`) |

*Honest negative & trade-off notes:* Bundled policies (`rl_single_plush_cem.json`, `rl_compact_8_5_cem.json`) are intentionally kept unchanged because they remain faster under non-`pico2` nominal mode (`~65 s` vs `~104 s`), while the Track 4 policy trades nominal speed for large `DriveShaper`/PI (`--pico2-loop`) resilience (`+266.8 pts` / `+210.4 pts` on `round_8_5in`, `+51.6 pts` on `square_10in`). Training `square_10in` directly from a zero-mean prior under simultaneous triple stress (`--sensed-mode --pico2-loop --g02-tolerance-in 1.0`) without curriculum converged to a `0/20` local minimum (`w[26]=0.010`), whereas training the ego-symmetric policy on `round_8_5in` transferred cleanly across both chassis.

#### Wave `v16` Colab `NVIDIA L4` Curriculum RL A/B Benchmark & Promoted `rl_mlp_sensed_pico2_policy` (Seeds `100–119`)

Agent-run paired-CRN comparison in deterministic `120 Hz` Jolt (`worker_pool/max_threads=1`, `--pin-cores=single`, held-out seeds `100–119`, `single_plush`, `--sensed-rl`) comparing the unchanged fast-nominal bundled linear presets (`rl_single_plush_cem.json`, `rl_compact_8_5_cem.json`) against Colab `NVIDIA L4`-trained candidates (`arena_sim/tools/colab_rl_trainer.py`, disjoint seeds `0..5`, `pop=128`): warm-started mixed-regime linear (`r85_lin_warm_mix`, `sq202_lin_warm_mix`) and 3-stage curriculum `rl-policy/2` `18 → 6 → 2` `tanh` MLP (`128` weights; promoted as additive **`rl_mlp_sensed_pico2_policy`** backed by `arena_sim/project/data/rl_mlp_sensed_pico2_cem.json`):

| Chassis & Regime (`100–119`, `--sensed-rl`, 20 seeds) | Bundled Linear (`DONE` / `Exch` / `Score` / `LV` / `Avg t`) | Colab Linear Warm-Mix (`DONE` / `Exch` / `Score` / `LV` / `Avg t`) | Promoted `rl_mlp_sensed_pico2_policy` (`rl-policy/2` MLP-6) |
| --- | --- | --- | --- |
| `square_10in` (`202 mm`, `R01 PASS`) · nominal (`adv-align`) | `20/20` / `20/20` / `308.8` / `0` / `64.4 s` | `20/20` / `20/20` / `313.8` / `0` / `110.4 s` | `20/20` / `20/20` / `303.3` / **`0`** / `114.3 s` |
| `square_10in` (`202 mm`) · `--pico2-loop` | `16/20` / `13/20` / `237.6` / `0` / `120.6 s` | `20/20` / `20/20` / `301.0` / `0` / `110.1 s` | **`20/20` / `20/20` / `310.0` (`+72.4`) / `0` / `114.6 s`** |
| `square_10in` (`202 mm`) · `--g02-tol 1.0` | `20/20` / `11/20` / `275.2` / `0` / `74.8 s` | `20/20` / `9/20` / `276.8` / `0` / `117.6 s` | `19/20` / `8/20` / `267.9` / **`0`** / `119.9 s` |
| `square_10in` (`202 mm`) · `--pico2-loop --g02-tol 1.0` | `17/20` / `12/20` / `229.1` / `0` / `118.7 s` | `19/20` / `10/20` / `272.0` / `0` / `111.5 s` | **`20/20` / `15/20` / `279.1` (`+50.0`, `1` P390) / `0` / `116.3 s`** |
| `square_10in` (`202 mm`) · `cw-align --pico2-loop` | `18/20` / `16/20` / `274.3` / `0` / `112.5 s` | — | **`18/20` / `20/20` / `277.5` / `0` / `112.1 s`** |
| `square_10in` (`202 mm`) · `enf-align` nominal | `19/20` / `19/20` / `287.8` / `5 LV` / `72.2 s` | `20/20` / `20/20` / `306.3` / `3 LV` / `117.1 s` | **`20/20` / `20/20` / `288.3` / `0 LV` / `131.0 s`** |
| `round_8_5in` (`190 mm`, `QA01`-contingent) · nominal | `20/20` / `20/20` / `372.5` (`9` P390) / `0` / `65.5 s` | `20/20` / `20/20` / `371.3` (`11` P390) / `0` / `97.8 s` | `20/20` / `20/20` / `363.3` (`6` P390) / **`0`** / `114.0 s` |
| `round_8_5in` (`190 mm`) · `--pico2-loop` | `2/20` / `8/20` / `86.0` / `0` / `83.6 s` | `19/20` / `20/20` / `333.5` (`4` P390) / `0` / `103.1 s` | **`20/20` / `20/20` / `347.8` (`+261.8`, `4` P390) / `0` / `111.4 s`** |
| `round_8_5in` (`190 mm`) · `--g02-tol 1.0` | `17/20` / `15/20` / `326.2` / `0` / `74.1 s` | `18/20` / `14/20` / `334.9` (`7` P390) / `0` / `102.3 s` | `18/20` / `14/20` / `320.0` (`4` P390) / **`0`** / `116.1 s` |
| `round_8_5in` (`190 mm`) · `--pico2-loop --g02-tol 1.0` | `4/20` / `6/20` / `112.0` / `0` / `90.7 s` | `18/20` / `16/20` / `314.8` (`4` P390) / `0` / `106.3 s` | **`17/20` / `14/20` / `295.1` (`+183.2`, `1` P390) / `0` / `113.9 s`** |
| `round_8_5in` (`190 mm`) · `cw-align --pico2-loop` | `5/20` / `8/20` / `118.1` / `0` / `91.2 s` | `18/20` / `20/20` / `316.0` (`3` P390) / `0` / `99.0 s` | **`19/20` / `19/20` / `319.5` (`+201.4`, `2` P390) / `0` / `109.1 s`** |
| `round_8_5in` (`190 mm`) · `enf-align` nominal | `20/20` / `20/20` / `329.3` / `1 LV` / `69.2 s` | — | **`20/20` / `20/20` / `317.8` (`1` P390) / `0 LV` / `125.3 s`** |
| **12-Regime Aggregate (`240` episodes)** | `178/240 DONE (74.2%)` · `246.4` · `6 LV` | — | **`231/240 DONE (96.25%, +53)` · `307.4 (+61.1)` · `19` P390 · `0 LV`** |

*Honest promotion & trade-off summary:* The Colab `L4` 3-stage curriculum broke the Wave `v15` `square_10in` `0/20` local minimum, and the single `128`-weight `rl-policy/2` MLP-6 was the **only** candidate across all 51 benchmarked cells (`1,020` synthetic episodes) to achieve **`0` line violations across all 12 regimes on both chassis** (`231/240 DONE`), so it is promoted strictly **additively** as `rl_mlp_sensed_pico2_policy` (with live analytical MLP Jacobian bars in `RlInspectorPanel`). Both existing fast-nominal linear presets (`rl_single_plush_cem.json` `64.4 s`, `rl_compact_8_5_cem.json` `65.5 s`) remain unchanged because warm-started mixed-regime linear candidates still slowed nominal cruise (`97.8–110.4 s`) and retained `2–3 LV` on `sq202 enf-align`.

#### Wave `v17` Bare-Floor Mechanism Pairing & Colab `NVIDIA L4` Fast-Pareto MLP Study (Seeds `100–119`)

Agent-run deterministic `120 Hz` Jolt evaluations (`worker_pool/max_threads=1`, `--pin-cores=single`, held-out seeds `100–119`, `square_10in`, `202 mm` track, `single_plush`, `--sensed-rl`, not physical hardware):

1. **Promoted `rl_mlp_sensed_pico2_policy` Paired with Bare-Floor Mechanisms (`G02 ±1.0 in`):**

| Mechanism & Pit Fixture (`square_10in 202 mm`, `G02 ±1.0 in`) | `--pico2-loop` | `DONE` | Physical Exch | Mean Score | `LV` | Mean Done Time |
| --- | :---: | ---: | ---: | ---: | ---: | ---: |
| `beveled_wedge_roller_scoop` · `0 mm` bare floor | off | **`20/20`** | **`20/20`** | **`299.75`** | **`0`** | `113.8 s` |
| `beveled_wedge_roller_scoop` · `0 mm` bare floor | on | **`18/20`** | **`18/20`** | `272.25` | **`0`** | `112.8 s` |
| `beveled_wedge_roller_scoop` · `14 mm` rails | on | **`19/20`** | **`20/20`** | **`296.25`** | **`0`** | `116.1 s` |
| `bore_mandrel_fork` · `0 mm` bare floor | off | **`19/20`** | **`19/20`** | **`293.50`** | **`0`** | `115.7 s` |
| `bore_mandrel_fork` · `0 mm` bare floor | on | **`19/20`** | **`18/20`** | **`285.35`** | **`0`** | `116.5 s` |
| `fork_and_54mm_gate` *(bare-floor negative control)* · `0 mm` bare floor | on | `17/20` | **`1/20`** | `231.90` | `0` | `120.7 s` |

2. **Colab `NVIDIA L4` Fast-Pareto MLP Candidates (`--speed-bonus-scale`, `pop=256`, Disjoint Seeds `0..5`) vs Retained `v16` MLP-6:**

| `square_10in 202 mm` Regime (`100–119`, `--sensed-rl`) | Retained `v16` `rl_mlp_sensed_pico2_cem.json` (`MLP-6`) | `v17_mlp6_fast` (`--init-policy v16`, `speed=1.1`, `24 gens`) | `v17_mlp8_fast` (`MLP-8`, `--curriculum`, `speed=0.85`, `36 gens`) |
| --- | --- | --- | --- |
| `adv-align` nominal | `20/20` · `303.25` · `0 LV` · `114.3 s` | `20/20` · `304.75` · `0 LV` · `110.3 s` | **`20/20` · `305.50` · `0 LV` · `56.6 s`** |
| `adv-align --pico2-loop` | `20/20` · `310.00` · `0 LV` · `114.6 s` | **`20/20` · `315.25` · `0 LV` · `111.6 s`** | `12/20` · `238.50` · `0 LV` · `151.1 s` |
| `adv-align --g02-tol 1.0` | `19/20` · `267.85` · `0 LV` · `119.9 s` | `20/20` · `273.20` · `0 LV` · `119.2 s` | — |
| `adv-align --pico2-loop --g02-tol 1.0` | **`20/20` · `279.05` (`1` P390) · `0 LV` · `116.3 s`** | `15/20` · `252.70` · `0 LV` · `119.1 s` | `4/20` · `185.15` · `0 LV` · `151.9 s` |
| `cw-align --pico2-loop` | `18/20` · `277.50` · `0 LV` · `112.1 s` | **`19/20` · `301.25` (`1` P390) · `0 LV` · `108.7 s`** | `11/20` · `204.75` · `0 LV` · `158.9 s` |
| `enf-align` nominal | **`20/20` · `288.25` · `0 LV` · `131.0 s`** | `19/20` · `292.75` · `2 LV` · `117.3 s` | — |
| **`sq202` 6-Regime Total (`120` ep)** | **`117/120 (97.5%)` · `287.65` · `0 LV`** | `113/120 (94.2%)` · `289.98` · `2 LV` | `47/80` (4-regime triage) · `0 LV` |

*Honest non-regression outcome:* Pushing `--speed-bonus-scale` exposed a clear speed-vs-robustness Pareto frontier: `v17_mlp8_fast` doubled nominal speed (`56.6 s`, `20/20`, `305.50`) at the cost of `--pico2-loop` resilience (`12/20`, `4/20` with `G02`), while `v17_mlp6_fast` shaved `3.0–4.0 s` and improved `nom`/`pico2`/`cw_pico2` scores but regressed `-5/20 DONE` on `pico2+G02` (`15/20`) and broke `0 LV` on `enf-align` (`2 LV`). Under the strict non-regression/`0 LV` promotion gate, the verified `v16` `rl_mlp_sensed_pico2_cem.json` weights were retained in `v17` (and re-verified at `117/120`, `0 LV` on `sq202` plus `20/20`, `363.25`, `6 P390`, `0 LV` on `r85` nominal after the `MissionRlPolicy`/`MissionPico2Loop` refactor).

#### Wave `v18` Colab `NVIDIA L4` LV-Guarded MLP-6 Promotion (`--lv-penalty`, `--worst-regime-weight`, Seeds `100–119`)

Agent-run paired-CRN comparison in deterministic `120 Hz` Jolt (`worker_pool/max_threads=1`, `--pin-cores=single`, held-out seeds `100–119`, `single_plush`, `--sensed-rl`, synthetic simulation — not physical hardware) after adding opt-in `--lv-penalty` (`15.0`) and `--worst-regime-weight` (`0.70`) to `train_modular_rl.py` / `colab_rl_trainer.py` and warm-starting two gentle MLP-6 candidates (`--init-std 0.08`, `pop=256`, `24 gens`, disjoint seeds `0..5`) on an ephemeral Colab `NVIDIA L4`:

| Regime (`100–119`, `--sensed-rl`, `20` seeds) | Prior `v16` `rl_mlp_sensed_pico2_cem.json` | Promoted `v18_lvguard` (`14 mm` rails, `speed=0.55`) | Paired-CRN Delta |
| --- | --- | --- | --- |
| `square_10in 202 mm` (`R01 PASS`) · `adv-align` nominal | `20/20` · `303.25` · `0 LV` · `114.3 s` | `20/20` · `303.25` · `0 LV` · `116.8 s` | `=DONE`, `=Score`, `0 LV` |
| `square_10in 202 mm` · `adv-align --pico2-loop` | `20/20` · `310.00` · `0 LV` · `114.6 s` | `20/20` · `307.75` · `0 LV` · `117.8 s` | `=DONE`, `-2.25`, `0 LV` |
| `square_10in 202 mm` · `adv-align --g02-tol 1.0` | `19/20` · `267.85` · `0 LV` · `119.9 s` | **`20/20` · `278.00` · `0 LV` · `124.1 s`** | **`+1 DONE`, `+10.15`** |
| `square_10in 202 mm` · `adv-align --pico2-loop --g02-tol 1.0` | `20/20` · `279.05` (`1` P390) · `0 LV` · `116.3 s` | `18/20` · `270.90` · `0 LV` · `123.4 s` | `-2 DONE`, `-8.15`, `0 LV` |
| `square_10in 202 mm` · `cw-align --pico2-loop` | `18/20` · `277.50` · `0 LV` · `112.1 s` | **`20/20` · `302.25` · `0 LV` · `118.5 s`** | **`+2 DONE`, `+24.75`** |
| `square_10in 202 mm` · `enf-align` nominal | `20/20` · `288.25` · `0 LV` · `131.0 s` | `19/20` · `275.00` · **`0 LV`** · `130.7 s` | `-1 DONE`, **`0 LV`** |
| `round_8_5in 190 mm` (`QA01`-contingent) · `adv-align` nominal | `20/20` · `363.25` (`6` P390) · `0 LV` · `114.0 s` | **`20/20` · `373.75` (`11` P390) · `0 LV` · `116.9 s`** | **`+10.50`, `+5` P390** |
| `round_8_5in 190 mm` · `adv-align --pico2-loop` | `20/20` · `347.75` (`4` P390) · `0 LV` · `111.4 s` | **`20/20` · `348.25` (`6` P390) · `0 LV` · `115.7 s`** | **`+0.50`, `+2` P390** |
| `round_8_5in 190 mm` · `adv-align --g02-tol 1.0` | `18/20` · `319.95` (`4` P390) · `0 LV` · `116.1 s` | **`19/20` · `345.05` (`5` P390) · `0 LV` · `122.8 s`** | **`+1 DONE`, `+25.10`, `+1` P390** |
| `round_8_5in 190 mm` · `adv-align --pico2-loop --g02-tol 1.0` | `17/20` · `295.10` (`1` P390) · `0 LV` · `113.9 s` | **`19/20` · `313.95` (`3` P390) · `0 LV` · `124.5 s`** | **`+2 DONE`, `+18.85`, `+2` P390** |
| `round_8_5in 190 mm` · `cw-align --pico2-loop` | `19/20` · `319.50` (`2` P390) · `0 LV` · `109.1 s` | **`20/20` · `333.50` (`1` P390) · `0 LV` · `112.5 s`** | **`+1 DONE`, `+14.00`** |
| `round_8_5in 190 mm` · `enf-align` nominal | `20/20` · `317.75` (`1` P390) · `0 LV` · `125.3 s` | **`20/20` · `318.00` (`1` P390) · `0 LV` · `127.8 s`** | **`=DONE`, `+0.25`, `0 LV`** |
| **12-Regime Aggregate (`240` episodes)** | `231/240 (96.25%)` · `307.43` · `19` P390 · `0 LV` · worst `17/20` | **`235/240 (97.92%)` · `314.14` · `27` P390 · `0 LV` · worst `18/20`** | **`+4 DONE`, `+6.71`, `+8` P390, `0 LV`** |
| Bare-floor `0 mm` · `beveled_wedge` (`pico2+G02`) | `18/20` · `18/20` Exch · `272.25` · `0 LV` · `112.8 s` | **`19/20` · `19/20` Exch · `288.50` · `0 LV` · `117.0 s`** | **`+1 DONE`, `+16.25`, `0 LV`** |
| Bare-floor `0 mm` · `bore_mandrel_fork` (`pico2+G02`) | `19/20` · `18/20` Exch · `285.35` · `0 LV` · `116.5 s` | `18/20` · **`19/20` Exch** · `280.35` · `0 LV` · `123.7 s` | `-1 DONE`, `+1` Exch, `-5.00`, `0 LV` |

*Honest promotion & negative-control note:* **`v18_lvguard`** passed the strict non-regression/`0 LV` gate — improving total completion to **`235/240 (97.92%)`**, lifting zero-shot `round_8_5in` across every single regime (`118/120`, `338.75`, `27` P390), raising the worst-regime floor from `17/20` to **`18/20`**, preserving **`0 LV`** across all 14 evaluated regimes (`280` episodes), and gaining `+5.63` mean pts across the two `0 mm` bare-floor stress cells at the cost of a modest `+4.45 s` more conservative pace (`120.95 s` vs `116.50 s`, well inside `180 s`) — so its weights were promoted into `arena_sim/project/data/rl_mlp_sensed_pico2_cem.json`. The second candidate **`v18_barefloor`** (trained with `--pit-rail-height-mm 0.0 --speed-bonus-scale 0.45`) reached **`20/20 DONE` (`20/20` Exch, `302.00`, `0 LV`, `112.0 s`, `+29.75` pts)** on bare-floor `beveled_wedge` and faster `sq202` nominal (`107.5 s`), but incurred **`1 LV`** on `sq202 enf-align` (`18/20`) and regressed to `16/20` on `sq202 pico2+G02`, so it was rejected under the strict `0 LV` promotion gate.

#### Wave `v19` Multi-Chassis Co-Training (`--also-configs`, `--mix-bare-floor`) CPU Triage (Seeds `100–119`)

Added opt-in `--also-configs` and `--mix-bare-floor` to `arena_sim/tools/colab_rl_trainer.py`. With Colab's active GPU slot occupied by an unrelated session (left untouched), two gentle warm-start MLP-6 candidates from `v18_lvguard` (`--init-std 0.05 --lv-penalty 15.0 --worst-regime-weight 0.70`) were trained locally on CPU (`numpy`, `pop=24–32`, `10–12 gens`) and evaluated in 5-regime deterministic `120 Hz` Jolt triage (`worker_pool/max_threads=1`, `--pin-cores=single`, seeds `100–119`, `--sensed-rl`, synthetic simulation — not physical hardware):

| Regime (`100–119`, `--sensed-rl`, `20` seeds) | Retained `v18_lvguard` (Colab `L4`, `pop=256`) | `v19_sweetspot` (CPU `pop=32`, `speed=0.72`) | `v19_multichassis` (CPU `pop=24`, `--also-configs r85 --mix-bare-floor`) |
| --- | --- | --- | --- |
| `sq202` · `adv-align --pico2-loop --g02-tol 1.0` | `18/20` · `270.90` · `0 LV` · `123.4 s` | `14/20` · `246.35` (`1` P390) · `0 LV` · `119.8 s` | **`19/20` (`13` Exch) · `268.10` · `0 LV` · `111.6 s`** |
| `sq202` · `enf-align` nominal | **`19/20` · `275.00` · `0 LV` · `130.7 s`** | `19/20` · `286.00` · `2 LV` · `128.1 s` | `17/20` · `252.00` · `4 LV` · `113.4 s` |
| `r85` · `adv-align` nominal | **`20/20` · `373.75` (`11` P390) · `0 LV` · `116.9 s`** | `20/20` · `364.75` (`10` P390) · `0 LV` · `113.3 s` | `20/20` · `371.25` (`9` P390) · `0 LV` · **`102.5 s`** |
| `r85` · `adv-align --pico2-loop --g02-tol 1.0` | **`19/20` · `313.95` (`3` P390) · `0 LV` · `124.5 s`** | `17/20` · `307.35` (`4` P390) · `0 LV` · `117.8 s` | `18/20` · `293.85` (`2` P390) · `0 LV` · **`111.7 s`** |
| Bare-floor `0 mm` · `beveled_wedge` (`pico2+G02`) | `19/20` (`19` Exch) · `288.50` · `0 LV` · `117.0 s` | `18/20` (`20` Exch) · `292.50` · `0 LV` · `116.3 s` | **`19/20` (`20` Exch) · `283.75` · `0 LV` · `113.9 s`** |
| **5-Regime Triage Total (`100` eps)** | **`95/100` · `304.42` · `14` P390 · `0 LV`** | `88/100` · `299.39` · `15` P390 · `2 LV` | `93/100` · `293.79` · `11` P390 · `4 LV` |

*Honest non-regression outcome:* `--also-configs --mix-bare-floor` demonstrably accelerated multi-chassis pace (`-11.8 s` to `-14.4 s`) and lifted `sq202_pico2_g02` (`19/20`, `13/20` Exch) even at `pop=24`, but small local CPU populations (`pop=24–32`, 2–3 train seeds) overfit the enforced-line boundary (`2–4 LV`). Under the strict non-regression/`0 LV` promotion gate, the verified Colab `L4` `v18_lvguard` weights in `arena_sim/project/data/rl_mlp_sensed_pico2_cem.json` were retained unchanged (and re-verified bit-for-bit `100/100` `EXACT` across all 5 triage regimes after the `MissionSensorPipeline` extraction).

#### Wave `v20` Colab `Tesla T4` Full-Scale Multi-Chassis + Mixed-Rail LV-Guarded MLP-6 Study (Seeds `100–119`)

Agent-run paired-CRN comparison in deterministic `120 Hz` Jolt (`worker_pool/max_threads=1`, `--pin-cores=single`, held-out seeds `100–119`, `single_plush`, `--sensed-rl`, synthetic simulation — not physical hardware) evaluating two full-scale (`pop=256`, `24 gens`, all `6` disjoint train seeds `0..5`) warm-start MLP-6 runs from `v18_lvguard` executed on an ephemeral Colab **`Tesla T4`** GPU (`PyTorch 2.14.1+cu130`, `L4`/`A100` regionally busy at launch) with `--also-configs r85` and elevated LV guards (`--lv-penalty 18.0–20.0`, `--worst-regime-weight 0.75–0.80`):

| Regime (`100–119`, `--sensed-rl`, `20` seeds) | Retained `v18_lvguard` (Colab `L4`, `pop=256`) | `v20_multichassis_t4` (`--also-configs r85 --mix-bare-floor`, `speed=0.65`, `lv=18`) | `v20_sweetspot_t4` (`--also-configs r85`, `speed=0.70`, `lv=20`) |
| --- | --- | --- | --- |
| `sq202` · `adv-align --pico2-loop --g02-tol 1.0` | `18/20` · `270.90` · `0 LV` · `123.4 s` | `17/20` · `251.55` · `0 LV` · `110.7 s` | **`19/20` · `273.20` · `0 LV` · `111.5 s`** |
| `sq202` · `enf-align` nominal | **`19/20` · `275.00` · `0 LV` · `130.7 s`** | `20/20` (`20` Exch) · `280.75` · `1 LV` · `110.1 s` | `20/20` (`1` P390) · `298.25` · `3 LV` · `115.5 s` |
| `r85` · `adv-align` nominal | **`20/20` · `373.75` (`11` P390) · `0 LV` · `116.9 s`** | `20/20` · `368.50` (`9` P390) · `0 LV` · **`99.6 s`** | `20/20` · `356.25` (`7` P390) · `0 LV` · `104.2 s` |
| `r85` · `adv-align --pico2-loop --g02-tol 1.0` | **`19/20` · `313.95` (`3` P390) · `0 LV` · `124.5 s`** | `19/20` · `304.20` (`2` P390) · `0 LV` · **`105.2 s`** | `17/20` (`16` Exch) · **`319.20`** (`2` P390) · `0 LV` · `110.8 s` |
| Bare-floor `0 mm` · `beveled_wedge` (`pico2+G02`) | `19/20` (`19` Exch) · `288.50` · `0 LV` · `117.0 s` | **`19/20` (`20` Exch) · `286.50` · `0 LV` · `109.0 s`** | `18/20` (`19` Exch) · `285.35` · `0 LV` · `110.1 s` |
| **5-Regime Triage Total (`100` eps)** | **`95/100` · `84` Exch · `304.42` · `14` P390 · `0 LV` · `122.5 s`** | `95/100` · **`86` Exch** · `298.30` · `11` P390 · `1 LV` · **`106.9 s`** | `94/100` · `85` Exch · **`306.45`** · `10` P390 · `3 LV` · `110.4 s` |

*Honest non-regression outcome:* Scaling `--also-configs r85` (+ `--mix-bare-floor`) to full GPU `pop=256 × 24 gens` on Colab `Tesla T4` confirmed clear pace (`-12.1` to `-15.6 s`), `sq202 enf-align` completion (`20/20`), and bare-floor exchange (`20/20` Exch) gains while reducing enforced-line violations from `4 LV` (`v19` CPU) down to `1 LV` (`v20_multichassis_t4`), yet `--speed-bonus-scale 0.65–0.70` still nudged `1–3 LV` on `sq202 enf-align` in `120 Hz` Jolt and dropped one single-regime floor to `17/20`. Under the strict `0 LV` non-regression gate, the verified Colab `L4` `v18_lvguard` weights (`235/240`, `27` P390, `0 LV`, `314.14`, worst regime `18/20`) in `arena_sim/project/data/rl_mlp_sensed_pico2_cem.json` are **retained unchanged**.

## Dual WebAssembly & Desktop Builds + Local Verification

`arena_sim/tools/export_all.sh` uses SHA-256-pinned **Godot 4.7.2-stable** and **`@mujoco/mujoco@4.1.0`** (`arena_sim/project/tools.lock.json`) to export:
- **Web (`arena_sim/dist/web/`):** Dual `Web_ST` (`dist/web/st/`) + `Web_MT` (`dist/web/mt/` via `coi-serviceworker.js`) sharing one deduplicated `./shared/index.pck` (`-1.82 MB`), lazy self-hosted `@mujoco/mujoco@4.1.0` WASM, and dual-runtime manifest-hash-keyed offline Service Worker cache.
- **Desktop Native:** `dist/linux/arena-sim.x86_64`, `dist/windows/arena-sim.exe`, `dist/macos/arena-sim.zip`.
- **Host Verification Boundary:** Verified natively on Linux `x86_64` headless/desktop (`dist/linux/arena-sim.x86_64`) and real headless Chromium across WebAssembly (`MT`, `ST` offline fallback, and blocked-storage) passes; native Windows `.exe`, native macOS `.zip`, physical iOS Safari, and physical robot/Pico 2 hardware were not executed in this Linux CI/container environment.

Run the complete local verification stack from the repository root:

```bash
# 1. Synced catalog, pure-Python unit suites, RL trainer, and MuJoCo 4.1.0 MJCF benches
python3 -B arena_sim/tools/sync_repo_data.py --check --offline
python3 -B -m unittest arena_sim/tools/test_sync_repo_data.py arena_sim/tools/test_benchmark_suite.py arena_sim/tools/test_export_compact_deck.py arena_sim/tools/test_compare_bench_telemetry.py -v
uv run --with numpy python -B -m unittest arena_sim/tools/test_colab_rl_trainer.py -v
uv run --with "mujoco==4.1.0" python -B -m unittest arena_sim/tools/test_train_modular_rl.py -v
uv run arena_sim/soft_contact/verify_mjcf.py --check
python3 -I tools/micropython_lint.py firmware/pico2

# 2. Godot 4.7.2 headless import (.gd.uid), all GDScript test suites, and Godot-invoking parity suites
GODOT_BIN="$(bash arena_sim/tools/install_godot.sh)"
bash arena_sim/tools/install_mujoco_wasm.sh
"$GODOT_BIN" --headless --path ./arena_sim/project --import --quit
"$GODOT_BIN" --headless --path ./arena_sim/project --script res://tests/run_tests.gd
python3 -B -m unittest arena_sim/tools/test_firmware_parity.py arena_sim/tools/test_mission_log_parity.py arena_sim/tools/test_pico2_bundle_cli.py -v

# 3. Export Web + Desktop targets and run 3-pass real-Chromium Playwright E2E verifier
bash arena_sim/tools/export_all.sh --target all --skip-import
./arena_sim/dist/linux/arena-sim.x86_64 --headless --quit-after 3
node arena_sim/tools/verify_web.cjs --dist arena_sim/dist/web --shots-dir arena_sim/dist/web-verify-screenshots

# 4. Full repository gate (Node + artifact verifiers + Python)
node tools/check-all.js
```

## Open-Source Credits

- **IEEE SoutheastCon 2027 Hardware Competition Organizers:** V3.0 manuals, June 2026 CAD clearances, and spare-tire specifications (`sources/`).
- **Pololu Corporation:** Published `#4754` (`37D × 70L mm`, `12 V`, `150 RPM`, `27 kg·cm`, `16 mm` D-shaft) motor specifications (`docs/motor-dimensions-published.md`).
- **Godot Engine `4.7.2-stable`** (MIT) & **Godot Jolt Physics** (MIT) — 3D simulation, rendering (`forward_plus` / `gl_compatibility`), and `120 Hz` rigid-body physics.
- **MuJoCo `4.1.0`** & **`@mujoco/mujoco@4.1.0` WASM** (Apache-2.0) — MJCF soft-contact elastomer, bare-floor scoop, and traction verification in Python and in-browser Web Worker.
- **Blender `4.0.2`** (GPL) — headless procedural `.glb` asset generation, LODs, and vertex AO baking.
- **AprilTag 3 (`tagStandard41h12`)** (BSD-2-Clause) — procedural pit-box fiducial textures (`IDs 1–3`).
- **`coi-serviceworker`** (MIT, inspired by Guido Zuidhof) — Cross-Origin Isolation Service Worker and offline manifest-hash caching for static GitHub Pages `SharedArrayBuffer` support.
- **Playwright & Chromium, Python 3.12, `uv`, Node.js** — automated headless, native, and 3-pass WebAssembly verification.
