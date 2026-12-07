# Arena Sim — 3D IEEE SoutheastCon 2027 Stock Car Race Simulator

**Live WebAssembly Simulator:** <https://dylanstechmann.github.io/roboticThingAvoidance/>  
**Historical Single-File Showcase (preserved untouched):** [`share/Showcase-v13.html`](../share/Showcase-v13.html)

> **Personal Hobby, Learning & AI-Assisted Simulation Notice:**  
> `arena_sim/` is an open-source 3D physics, controls, and soft-contact learning simulator for the owner's personal hobby project around the IEEE SoutheastCon 2027 Stock Car Race (hardware matches April 17, 2027). Most software, Blender assets, controllers, RL policies, and verification harnesses were developed with AI assistance across many sessions; all simulator evaluations are **agent-run, synthetic `120 Hz` Jolt evaluations** and are labeled as such. **Nothing here is physically measured hardware or a competition-qualified robot.** This project is independent of the FAU team's own work.

## Stack & Architecture

- **Engine & 3D Physics:** **Godot 4.7.2-stable** + **Jolt Physics** stepping at a fixed `120 Hz` (`1/120 s`), featuring a continuous-collision 6-DOF robot rig, unmasked Jolt contact reporting (`max_contacts_reported = 64`, `signed_sep <= 1.5 mm`), 4-mode `CameraRig`, `ImmediateMesh` sensor/path/collider overlays, and physical tire acquisition (`AnimatableBody3D` lifting forks + continuous `54 mm` prismatic retention gate or compliant roller scoop — zero pickup welds).
- **Rulebook-Aligned Arena Styling & Robotics Workshop (GM2 Appendix B & E):** Studio IBL lighting with deterministic procedural PBR textures (painted plywood track grain, `1×4` lumber wall grain, troweled concrete floor, contact shadow decals), gray racecourse walls/dividers (`-15/lap` scored separately from black pit perimeter walls per GM2 V3.1 §3.2/§3.6), matte white Start Box and Pit Boxes `#1–#3` with crisp `Label3D` stencils and an illuminated cyan active-target highlight (`TARGET #N`, transitioning to glowing emerald `PARKED #N` upon GM2 V3.1 `>75%` final parking), sculpted Melissa & Doug `#9168`-style rounded plush cars with cream-walled wheels, an animated Lap-3 victory flag, and a dressed robotics lab backdrop (tubular steel table frame, workbench + pegboard, wainscoting, overhead light housings, and east-wall storage rack; auto-hidden on `Low` quality).
- **100% Open-Source Procedural PBR Assets (`arena_sim/assets_pipeline/`):** **Blender 4.0.2** (`bpy`, `bmesh`, `BVHTree`) generates **24 normalized Tier-1 `.glb` modules** (zero primitive robot fallbacks remaining — including sculpted Pico 2 PCB + LiFePO4 battery + mushroom E-stop electronics pack, hex aluminum risers, flanged wheel hubs, M12 onboard camera module, micro flag servo, and 54 mm retention gate bar) + 3 `tagStandard41h12` textures (`1.69 MiB / 5.00 MiB` cap) with 3 explicit LOD tiers (`LOD0_High` enabled by default on desktop web) and baked `COLOR_0` vertex ambient occlusion from `arena-catalog.json` and published Pololu `#4754` specs — **zero vendor STEP/STL/F3D imports**.
- **Verified Soft-Contact Benches (`arena_sim/soft_contact/`):** **MuJoCo 4.1.0** runs three self-contained MJCF focus benches natively in the browser via a strictly lazy `@mujoco/mujoco@4.1.0` (Apache-2.0) WASM Web Worker (`workerStarted === false` at boot), via an optional loopback-only Python HTTP sidecar (`127.0.0.1` / `localhost` / `::1`), or via a calibrated Kelvin-Voigt analytical fallback.
- **Zero External Runtime Calls:** Self-hosted WebAssembly (`Web_MT` + `Web_ST`), self-hosted `@mujoco/mujoco@4.1.0` WASM, and `coi-serviceworker.js` run cleanly offline/static with zero CDN requests.

## Controls & Cameras

| Input / Control | Action |
| --- | --- |
| `1` / `2` / `3` / `4`, `I`, `M` | Switch cameras: **Orbit** (LMB/RMB drag orbit, Shift+LMB or MMB pan, wheel zoom), **Chase**, **Onboard** (front camera mast), **Walk** (`WASD`, `Shift` sprint, `C` crouch, `V` 1P/3P toggle); press `I` to toggle the bottom-right 30 Hz **Picture-in-Picture (PiP) Onboard FPV** feed and `M` to toggle the bottom-left **2D Tactical Track Minimap** (both opt-in, default OFF for zero idle GPU cost) |
| Top Pit-Wall Presets | One-tap workflows: **Run Match**, **Swap Parts**, **Exploded**, **Soft Bench**, **Edit Arena**, **Drive** |
| **Replay Scrubber, Timeline Bar & Log Import** (`World & Run` / `Save & RL`) | Scrub 20 Hz recorded match frames (`0.25x–2x`) over a custom phase-colored **ReplayTimelineBar** with clickable milestone/contact pins (`L1/L2/L3`, `EXCH`, `PARK`, `W`, `V`), jump between contacts (`< Contact` / `Contact >`) or milestones (`< Event` / `Event >`), export/reload portable `arena-sim/replay/1` JSON or canonical **`schemas/mission-log-v1.json` JSONL** (reconstructed in 3D via EKF), and restore exact live physics state via **Exit Live** (`Esc`) |
| `W` / `A` / `S` / `D` or Arrows | Drive & steer in **Manual Teleop** (`Drive` preset), or walk in **Walk** camera |
| `Q` / `E`, `F`, `Space` | Raise/lower fork lift (`Q`/`E`), toggle `54 mm` retention gate (`F`), brake / E-stop (`Space`) |
| `B`, `[` / `]` / `R`, `Delete` | Toggle **Build Mode** (`B`); inside Build Mode rotate selected item `±15°` (`[` / `]` / `R`) or delete (`Delete`); outside Build Mode step eval seeds (`[` / `]`) or reset the match (`R`) |
| `P`, `+` / `-`, Top `1x` Chip | Pause / Resume physics (`P`, Orbit/Walk stay responsive at `1x`), step sim speed (`+`/`-`), or tap the top Pit-Wall speed chip (`1x → 2x → 4x → 8x → 0.5x`) |
| Mobile / iOS Touch HUD | Auto-enabled on touch devices and iOS Safari (`Web_ST` WASM-SIMD) with non-overlapping D-pad + Lift/Gate/Cam/Pause action pad |

## Obstacle Scale Presets & 8 Ruleset Worlds

All 8 ruleset worlds are synced read-only from `software/stockcar/worlds.json` and `derived/organizer-cad-v10/field-v10.json` into `arena_sim/project/data/arena-catalog.json`:

| Obstacle Preset | Dimensions (`L × W × H`) | Basis & Provenance |
| --- | --- | --- |
| `single_plush` *(interactive boot default)* | `~5.0 × 4.2 × 4.0 in` | **Estimated (not caliper-measured)** from GM2 Appendix E field photo (`derived/GM2-V3.1/media/image8.tmp`) and Melissa & Doug `#9168` 4-pack packaging (ASIN `B00EX5K1GG`) |
| `guide_4pack` | `8.55 × 8.20 × 4.50 in` | Literal Build Guide p. 11 dimensions (matching the 4-pack retail packaging box) |
| `world_default` | Per-world catalog value | Exact legacy study parity (`8.55 × 8.2 × 5.5 in`, or `8.0 × 4.0 × 4.0 in` on `adv-small`) |

| World ID | Ruleset & Geometry | Status |
| --- | --- | --- |
| `world-ccw-line-sq-adv-align` *(default)* | CCW oval, literal checkered lap line (QA06), square 10 in body, advisory lanes | Baseline assumption |
| `world-ccw-gate-sq-adv-align` | CCW oval, route-progress gate lap model, square 10 in body | Open-QA variant |
| `world-ccw-line-rd-adv-align` | CCW oval, literal checkered lap line, round 10 in body (QA01) | Open-QA variant |
| `world-ccw-gate-rd-adv-align` | CCW oval, gate lap model, round 10 in body | Open-QA variant |
| `world-ccw-line-sq-adv-yaw` | CCW oval, random-yaw plush obstacles (QA03 worst-feasibility case) | Open-QA variant |
| `world-cw-line-sq-adv-align` | Clockwise (CW) lap direction (QA06) | Open-QA variant |
| `world-ccw-line-sq-enf-align` | Enforced straightaway white-line lane rule (QA04) | **Experimental Placeholder** (not an organizer ruling) |
| `world-ccw-line-sq-adv-small` | Smaller `8.0 × 4.0 × 4.0 in` toy obstacle (QA03) | **Experimental Placeholder** (not an organizer ruling) |

Additional live toggles in **World & Run**:
- **Quick Showcase Demos (1-Click):** Launch curated scenarios (`RL CEM (20/20)`, `Sensed Map`, `CW Race`, `Round+Scoop FPV`, `Compact 8.5" 390`, `4-Pack Stress`) in one tap or click **Copy Link** right in `World & Run` — active scenario parameters also auto-sync to the browser address bar (`history.replaceState`, zero reload) and boot directly via `?demo=compact_8_5_round` or `?demo=round_scoop_fpv`.
- **Obstacle Scale:** `Single Plush Car (~5.0 × 4.2 in, GM2 photo est.)`, `Build Guide p.11 Literal (8.55 × 8.2 in, 4-pack box)`, or `World Catalog Default`.
- **Center Divider & Outer Walls:** `cad_1x1` (`1.00 × 1.00 in`), `v3_1x2_on_edge_actual` (`0.75 × 1.50 in`), `v3_1x2_flat_actual` (`1.50 × 0.75 in`); `1.00 in` CAD nominal vs `0.75 in` actual `1×4` lumber outer walls.
- **Controllers:** `Classical Planner`, `Sensed Recovery (ToF + Cam)` (4-state EKF + online `VehicleMap` with ToF ray-clearing, occlusion filtering, median front-face debiasing under noisy range clouds, and overlapping fragment merge), `RL CEM (Single Plush 3D-Safe, Synthetic)` (`res://data/rl_single_plush_cem.json`), `RL CEM (Compact 8.5" Bidir, Synthetic)` (`res://data/rl_compact_8_5_cem.json`, ego-symmetric CCW+CW CEM trained on disjoint seeds `0..5`), legacy catalog policies (`rl_v2_policy`, `rl_v3_primary_policy`), `Custom rl-policy/1` & `rl-policy/2` (compact MLP `18 → H → 2`), and `Manual Teleop`.
- **Reference Ghost Run Comparison & Split-Delta Overlay (OFF by default at boot):** Pin any live, completed, or imported (`arena-sim/replay/1` or `mission-log-v1`) run as a **Reference Ghost** from `World & Run` or the `ReplayScrubberBar`; the pinned reference persists across match resets and controller swaps, renders as a warm gold dashed 3D trajectory ribbon with a finish pin and time-matched ghost footprint ring (also shown on the 2D Tactical Minimap when enabled), and streams live split-delta telemetry (Score Δ, Time Δ, Min Wall/Plush Clearance Δ, Contact Count Δ, and Ghost Separation) in the Pit-Wall panel and on `window.__ARENA_SIM__` (`pinReferenceGhost`, `setReferenceGhostVisible`, `clearReferenceGhost`, `getReferenceGhostComparison`).
- **Sim-to-Real Hardware Noise Profiles:** Deterministic seeded perturbation profiles selectable in **World & Run** and CLI (`--noise-profile nominal|bench_conservative|harsh_floor`, `--preset noise_audit`): `nominal` default for bit-identical baseline benchmarks, `bench_conservative` for pre-floor E02/E03 sag/slip/ToF tolerances, and `harsh_floor` for venue stress testing — logged in `arena-sim/telemetry/1` and saves.
- **Live Pit-Wall Telemetry Sparklines, Browser Batch Sweep Lab & Paired-CRN A/B Duel:** Expandable 4-channel rolling `10 Hz` telemetry sparkline panel in the bottom-left Pit-Wall (Speed, Bus Voltage with `10.5 V` sag reference, Tire Slip, and EKF Pos Err — default collapsed so the 3D arena stays unobstructed), plus a non-blocking frame-budgeted **Browser Batch Sweep Lab** in **World & Run** (`5-Seed Quick`, `20-Seed Eval`, `Harsh Noise (5)`, 1-click **Paired-CRN A/B Controller Duel** with `Δ Mean` & `W/T/L` over identical seeds, live progress bar, summary stats, and one-click CSV/Markdown export).
- **Tire Exchange, Plush Physics, Seeds, Pause Stepping & Splits:** Physical Jolt exchange vs `8.0 s` Timed Parity; movable `0.20 kg` plush vs rigid blockers; real `120 Hz` Jolt pause stepping (**Step +0.1s** button or `.` / `Shift+.` for `12` or `1` tick while paused); `0..3` training seeds, `100..119` evaluation seeds with **Prev Seed** / **Next Seed** buttons (or `[` / `]` keys outside Build Mode), exact GM2 V3.1 §3.6 scoring (`390` robot pts + `10` off-field publicity = `400`, `<= 180.0 s` finish cutoff, gray course wall vs black pit wall separation, `>75%` pit-box overlap `Park: +15 (XX%)`, live `Lost: -X GrayWall | -Y Veh` breakdown), live lap-split timing (`L1`, `L2`, `Exch`, `L3`, `<165 s` bonus headroom), automatic match-completion score toasts, and a **Session Run Ledger** for side-by-side A/B comparisons across controllers, chassis, and seeds with one-click **Export CSV** and **Copy Markdown** table export (also included in `arena-sim/telemetry/1` exports).
- **Visuals, Curvature-Colored 3D Route, EKF Ghost Trail, Live Proximity Brackets, Tactical Minimap, FPV Reticle, Contact Heatmap, Workshop Tours & Lighting:** `Tier-1 PBR` vs `Tier-0 Block` geometry toggle (`high` default on desktop web, `low`/`medium` on mobile), one-click desktop top-bar camera switcher (`Cam: Orbit / Chase / FPV / Walk`), 4 smooth **Workshop Camera Tour** viewpoints (`Overview`, `Pit Exchange`, `East Hairpin`, `Start Box`), toggleable **Lighting Mood** (`Studio Bright` default vs `Pit Contrast`), pure-`_draw()` bottom-left **2D Tactical Track Minimap** (`M` hotkey — live arena map with pit-box highlight, planned path, driven & EKF trails, plush/human obstacles, online magenta `VehicleMap` clusters, contact pins, robot footprint + EKF ghost), 2D tactical **FPV AprilTag / Start-Flag Reticle** mounted over both PiP FPV and full-screen Onboard FPV, expanding **Contact Impact Pulse Rings** & toggleable **`Contact Heatmap`** (`4×4 in` floor density bins aggregating live + Browser Batch Sweep contacts), live color-coded **3D Proximity Clearance Brackets** (emerald `>= 1.0 in`, amber `0.3–1.0 in`, crimson `< 0.3 in` on the existing `clearance_gaps` layer when within `6.0 in` of gray course walls or plush obstacles) paired with per-run **Min Wall / Plush Clearance Margin** tracking in the Score Breakdown, Run Ledger & Telemetry JSON, interactive Controls & GM2 V3.1 Quick-Reference modal (`?` button or `?`/`H` hotkey), dynamic CCW/CW track floor direction chevrons, contextual cockpit telemetry pill, subtle translucent ToF rays & camera frustum, **curvature-colored 3D planned route** (cyan straightaways → amber curves → coral hairpins) with **periodic directional flow chevrons**, **Driven Trail & contact pin markers** paired with a **dashed violet EKF-estimated ghost trail** (rendered when EKF Ghost is enabled or during replay), **3D Sensed Map** (online ToF-discovered `VehicleMap` clusters with ray-depth center estimation on passable compact builds), 10 in sizing box, and Jolt colliders.

## Modular Robot Configurator, Exploded Assembly & Pre-Build Checklist

- **Swap Parts (`robot-config/1`) & Interactive Workbench Calibration Editor:** Choose one-tap **Quick Build Profiles** (`Baseline 190mm (CAD)`, `Mule Square 202mm`, `Round + Scoop 202mm`, `Compact Round 8.5" (202mm)`) or custom dimensions for chassis (`square_10in`, `round_10in`, `round_8_5in`, `square_8_5in`, `custom`), dual gearmotors (`pololu_4754_70to1`, `high_speed_50to1`, `high_torque_100to1`, `custom`), wheels & track (`80mm_rubber`, `60mm_high_grip`, `90mm_wide`, `custom`), pickup mechanism (`fork_and_54mm_gate`, `compliant_roller_scoop` with animated roller spin, `none_race_only`), and sensor suite (`tof_5ray_plus_cam`, `tof_9ray_wide_plus_cam`, `reflectance_and_cam_only`); expand **Workbench Calibration Overrides (E02/E03)** to dial in physical caliper/floor measurements (wheel OD, track, motor RPM, bus voltage, surface `mu`, chassis mass), export `caliper-bench/1` JSON, or reset to nominal catalog specs in one tap.
- **Live Compliance Gate Badges:** Evaluates the `10.0 × 10.0 × 10.0 in` sizing box (`PASS`/`FAIL` — smaller footprints like `round_8_5in` are rulebook-legal under GM2 `<= 10.0 in` max limits) and the `>= 8.0 mm` inboard motor-body clearance (`PASS`/`FAIL` — default `190 mm` track measures `7.80 mm` and fails until widened to `>= 190.4 mm`, matching the Pololu `#4754` `37D × 70L mm` CAD check, with a one-tap **Auto-Fix Motor Gap → 202 mm** button when failing).
- **Assembly & BOM, Interactive 2D Parametric CAD Deck Blueprint, Hardware Bench Bridge & One-Click 9-File Browser Fabrication Pack (`.zip`):** Interactive Exploded Assembly slider (`0%–100%`) with animated play/assemble toggle, `10.0 in` sizing-box wireframe cage, **Interactive 2D Parametric CAD Deck Blueprint** (`DeckBlueprintPanel` — renders the active synthetic/unmeasured deck outer contour, wheel & front-intake cutouts, color-coded motor/caster/skid/Pico/battery/E-stop holes with hover coordinate inspection, **click-to-measure hole-to-hole / point-to-point distance & edge-to-edge ligament callouts in `mm`** with live rubber-band preview, toggleable **physical-footprint overlays** for wheel sweep envelopes, Pololu `#4754` motor bodies + inboard motor-gap caliper, and the `254 mm` sizing-box boundary, a compact **cutout & hole tolerance check summary**, dashed centerlines, true-scale `100 mm` calibration bar, and an explicit synthetic/unmeasured CAD notice, refreshing dynamically whenever parts or track change and staying zero-overflow on desktop `1280×720` and mobile `430×932` portrait viewports), dynamic open-source parametric BOM table, pre-build caliper & bench polishing checklist, one-click **Download Fab Pack (`.zip` · 9 files)** (pure-GDScript PKZIP archive verified by Python `zipfile.ZipFile.testzip()` and `verify_manifold_stl_mesh` in `test_mission_log_parity.py`, bundling all 3 watertight closed 2-manifold binary STLs — `deck.stl`, exact `6.905 mm` shaft-down `rear_caster_riser.stl`, `5.0 mm` `scoop_mount_bracket.stl` — plus true-scale `1:1` `deck_drill_template.svg` with `100.0 mm` calibration check bar, provisional `pico2_wiring_pinout.svg`, ASCII R12 `deck_2d.dxf`, `compact_deck_fit_report.json`, `config_sim_export.py`, and `pico2_bench_checklist.md`, zero CLI required), individual export buttons for each STL / DXF / SVG / Pico 2 `.py` / Firmware JSON / Build Sheet `.md`, and **Import Caliper / Bench JSON** (supports both `caliper-bench/1` and `tools/bench/fit_motor.py`'s `motor-calibration/v1` output with atomic validation).
- **Pure-Python 8-File Parametric Printable Fabrication Pack (`arena_sim/tools/export_compact_deck.py`):** Zero-vendor-CAD stdlib-only generator consuming any `robot-config/1` JSON (defaulting to `round_8_5in` + `compliant_roller_scoop` @ `202.0 mm` track) to emit 3 verified watertight closed 2-manifold binary STLs (`compact_deck_8_5in.stl`, `6.91 mm` shaft-down `rear_caster_riser.stl`, `5.0 mm` `scoop_mount_bracket.stl`), true-scale `1:1` `compact_deck_drill_template.svg` (`100.0 mm` scale check bar), provisional `pico2_wiring_pinout.svg`, ASCII R12 `compact_deck_2d.dxf`, shaft-down stack-up/ligament `compact_deck_fit_report.json`, honest E02/E03 `pico2_bench_checklist.md`, and optional CadQuery `--step`:

```bash
python3 -B arena_sim/tools/export_compact_deck.py --out-dir /tmp/compact_deck_8_5in
# Optional: pass an exported robot-config/1 JSON and --step (requires cadquery)
python3 -B arena_sim/tools/export_compact_deck.py --config robot-config.json --out-dir /tmp/custom_deck
```

## Build Mode, Persistence & Run Telemetry

- **Edit Arena (Build Mode):** Place, drag, `Tab` / `Shift+Tab` keyboard selection cycling, Arrow-key precision nudge (`0.5 in`, or `Shift+Arrow` `0.1 in`), duplicate (`Ctrl+D`), rotate, resize individual items or click **Apply All** (`L×W` caliper bulk-resize across every plush vehicle, undoable in one step), or delete `plush_single`, `plush_guide`, `plush_small`, `human_disc` (`10 in` safety floor disc), `tag_post`, `flag_post`, and `pit_rail` items with live corridor squeeze warnings (`gap < robot_width_in`), automatic route replanning, 32-step **Undo / Redo (`Ctrl+Z` / `Ctrl+Y` / `Ctrl+Shift+Z` or `Undo`/`Redo` buttons)** across placements, drags, nudges, duplicates, edits, bulk resizes, deletions, and resets, and one-tap **Reset Layout** (restoring the active seed's default obstacles without leaving Build Mode); press `Esc` to close the panel/help or `0`/`Home` to re-center the active camera.
- **Save / Load, Live RL Inspector, Configurable In-Browser `20 Hz` CEM RL Trainer (Presets, Fitness Curve, Per-Seed Held-Out Duel & Policy Snapshots), Mission Log v1 Export/Import & Telemetry (`Save & RL` tab):** Inspect all 18 live normalized observations, top-3 linear feature weight drivers, and `(v_cmd, w_cmd)` throttle/steering outputs right above the fold in the pure-`_draw()` **Live RL Observation & Action Inspector**; evolve custom 38-weight ego-symmetric `rl-policy/1` weights right in the browser with the non-blocking **In-Browser RL Policy Trainer (`20 Hz` synthetic kinematics CEM)** using selectable presets (**Quick Demo** `4 gen × 8 pop` on `[0, 1]`, **Multi-Seed Generalization** `5 gen × 10 pop` on disjoint `[0, 1, 2, 3]`, or **Deep Generalize** `8 gen × 12 pop` on `[0, 1, 2, 3]`, strictly rejecting held-out eval seeds `100–119`), watch the live **`CemFitnessChartPanel`** generation curve (Best Fitness, Elite Mean, `390/390` dashed reference line, prominent synthetic `20 Hz` caption), launch one-click **Duel vs Classical (`100–104`)** with **per-seed scores** (`100:ptsA/ptsB · 101:...`), switch between or head-to-head duel multiple **in-session browser-trained policy snapshots** (up to 8 retained in-session without leaving the browser), load any snapshot straight into `120 Hz` 3D Jolt, or export its JSON; export and atomically import `arena-sim/save/1` scenarios, activate built-in 3D-safe CEM policies, import custom `rl-policy/1` & `rl-policy/2` JSON policies (with atomic rollback on malformed or wrong-length weights), export `robot-config/1`, export **and 3D-reimport** canonical **`schemas/mission-log-v1.json` JSONL** (`Export Mission Log (.jsonl)` / `Import Mission Log (.jsonl)` — validated against `software/stockcar/replay.py`, directly replayable via `python3 -I tools/replay-log.py`, and scrubbable in 3D via EKF reconstruction; verified by `arena_sim/tools/test_mission_log_parity.py`), download `arena-sim/telemetry/1` JSON, and click **Copy Share Link** to generate direct URLs (`?world=...&seed=...&obs=...&ctrl=...&cam=...&profile=...&speed=...`) that boot straight into that configuration on GitHub Pages.

## MuJoCo 4.1.0 Soft-Contact Focus Benches

Open **Soft Bench** to inspect elastomer and drivetrain contact phenomena in real MuJoCo `4.1.0` WASM (or local sidecar / analytical fallback) with a live pure-`_draw()` **2D Soft-Contact Physics Cross-Section Visualizer** (animating fork lift, 54 mm gate stroke, elastomer compression/tilt, plush indentation/yaw kick, and wheel-vs-curb slip/tipping alongside force gauges vs MuJoCo `4.1.0` nominal reference bands), one-tap **Nominal Test** vs **Overload Test** toggles, live **Delta vs MuJoCo Nominal** readouts, and **Export Bench JSON** snapshot downloads (`arena-sim/soft-contact-snapshot/1`). Operator commands are intentionally unclamped so unsafe inputs trigger honest overload alarms:

| Bench ID | Focus | Nominal | Overload Alarms |
| --- | --- | --- | --- |
| `tire_acquisition_bench` | Dual inner tines in `52 mm` pit rails + `54 mm` retention gate | `8 N` lift, `4 N` gate, `0 mm` offset → `+54.3 mm` lift | `mujoco_lift_stall`, `mujoco_gate_pinch_jam`, `mujoco_tire_drop` |
| `plush_obstacle_contact_bench` | `10 in` bumper vs deformable `0.20 kg` plush in `22.5 in` corridor | `0.25 m/s` nudge → smooth deflection (`~2.0 N` peak) | `mujoco_plush_wedge_stall` (`~88.5 N` peak at `1.0 m/s`, `45 mm` offset) |
| `drivetrain_traction_curb_bench` | 6-DOF Pololu `#4754` drivetrain + adjustable `1 in` divider curb | `0.30 m/s`, `mu = 0.35` → `slip <= 0.11`, `tip < 2 deg` | `mujoco_wheel_slip_limit`, `mujoco_chassis_tip_risk` |

## Parametric Modular RL Trainer (`arena_sim/tools/train_modular_rl.py`)

Export `robot-config/1` JSON from the HUD, train a matched 18-observation / 38-weight linear `tanh` policy with deterministic domain-randomized CEM using **rigid-wall physics** (matching 3D Jolt barriers by default; pass `--no-rigid-walls` for legacy comparison), a zero-mean differential-drive symmetric exploration prior, and strictly disjoint train/eval seeds, and optionally emit a self-contained MuJoCo `4.1.0` MJCF robot model:

```bash
uv run --no-project --python 3.12 python -B arena_sim/tools/train_modular_rl.py \
  --config robot-config.json --out policy.json \
  --world world-ccw-line-sq-adv-align --obstacle-preset single_plush \
  --train-seeds 0,1,2,3,4,5 --generations 35 --population 32 \
  --max-steps 2200 --workers 8 --seed 20261205 --emit-mjcf robot.xml
```

Optional trainer flags: `--arch linear|mlp --hidden-dim <H>` (emit backward-compatible `rl-policy/1` linear or `rl-policy/2` compact `tanh` MLP weights, `2 <= H <= 64`), `--also-worlds <w1,w2>` (co-train & evaluate across multiple ruleset worlds), `--ego-symmetric` (enforce strict 8-weight left/right differential-drive mirror symmetry), and `--workers <N>` (deterministic parallel candidate evaluation, byte-identical to `--workers 1`).

- **Built-in 3D-Safe Policies:**
  - `arena_sim/project/data/rl_single_plush_cem.json` (`rl_single_plush_policy`): trained on `square_10in` seeds `0..5` (disjoint from eval seeds `100..119`).
  - `arena_sim/project/data/rl_compact_8_5_cem.json` (`rl_compact_8_5_policy`): bidirectional (`CCW` + `CW`), ego-symmetric 38-weight CEM policy trained specifically for `round_8_5in` + `compliant_roller_scoop` (`202 mm`) on disjoint seeds `0..5`.
  - Sealed legacy weights (`rl_v2`, `rl_v3_primary`) in `arena-catalog.json` remain untouched for baseline comparison.
- Import any custom `policy.json` back into the **Save & RL** tab or evaluate it headlessly via `live_mission_sweep.gd --policy=policy.json`.

## Live-Physics Mission Sweep (Agent-Run, Synthetic `120 Hz` Jolt)

`arena_sim/tools/benchmark_suite.py` wraps `live_mission_sweep.gd` to run parallel headless Jolt (`120 Hz`) matches with unmasked contact reporting, drivetrain stiction, stall-watchdog recovery, deterministic hardware noise profiles (`--noise-profile`), optional rising-edge contact hotspot clustering (`--trace-contacts`), paired Common-Random-Numbers (`--compare baseline.json`) diffs, and atomic `--json-out` / `--csv-out` / `--md-out` report exports across evaluation seeds (synthetic simulation only — not physical hardware validation):

```bash
# Quick parallel benchmark with contact-hotspot tracing & JSON report
python3 -B arena_sim/tools/benchmark_suite.py \
  --world world-ccw-line-sq-adv-align --obstacle-preset single_plush \
  --mode classical --seeds 100-109 --track-mm 202.0 \
  --trace-contacts --workers 4 --json-out /tmp/bench.json

# Or run built-in multi-world / noise presets: --preset quick | core | showcase | noise_audit | compact_audit | all8
python3 -B arena_sim/tools/benchmark_suite.py --preset compact_audit --workers 4
```

Supported CLI overrides (also accepted directly by `live_mission_sweep.gd`): `--world`, `--obstacle-preset` (`single_plush|guide_4pack|world_default`), `--mode` (`classical|sensed_recovery|rl_single_plush_policy|rl_compact_8_5_policy|rl_v2_policy|rl_v3_primary_policy`), `--noise-profile` (`nominal|bench_conservative|harsh_floor`), `--sensor-suite` (`tof_5ray_plus_cam|tof_9ray_wide_plus_cam|reflectance_and_cam_only`), `--policy=<path.json>`, `--chassis`, `--mechanism`, `--motor`, `--wheel`, `--track-mm`, `--divider`, `--wall-in`, `--trace-contacts`, `--json-out <file.json>`, `--csv-out <file.csv>` (RFC 4180 per-episode CSV aligned with the HUD Run Ledger), and `--compare <baseline.json>`.

### Agent-Run Synthetic `120 Hz` Jolt Evaluation Summary

All runs below are **agent-run synthetic Jolt simulations** on reserved evaluation seeds (`100..119`), not physical hardware measurements:

| World, Obstacle Preset & Controller | Seeds | `DONE` (3 laps + parked) | Physical Pit Exchange (`25+40`) | Mean Score | Notes |
| --- | ---: | ---: | ---: | ---: | --- |
| `ccw-line-sq-adv-align` · `single_plush` · **`round_8_5in` + `roller_scoop` (`classical`, `202 mm`)** | `100–119` (20) | **`20/20` (100%)** | **`20/20` (100%)** | **`390.0/390`** | Rulebook-legal compact `8.5 in` round deck (`19.8 mm` motor gap PASS): **`20/20` perfect `390/390`**, `20/20` `Rec=0`, `20/20` `wc=0`, `75.4 s` avg, `0` LV |
| `ccw-line-sq-adv-align` · `single_plush` · **`round_8_5in` + `roller_scoop` (`rl_compact_8_5_policy`, `202 mm`)** | `100–119` (20) | **`20/20` (100%)** | **`20/20` (100%)** | **`390.0/390`** | Dedicated bidirectional ego-symmetric CEM trained on disjoint seeds `0..5`: **`20/20` perfect `390/390`**, `20/20` `Rec=0`, `20/20` `wc=0`, **`63.0 s` avg**, `0` LV |
| `ccw-line-sq-adv-align` · `single_plush` · **`round_8_5in` + `roller_scoop` (`sensed_recovery`, `202 mm`, zero oracle)** | `100–119` (20) | **`20/20` (100%)** | **`20/20` (100%)** | **`390.0/390`** | Online ray-depth `VehicleMap` (with split-cluster merge + outlier guard) + 4-state EKF: **`20/20` perfect `390.0/390`** (`+6.2` vs Wave 52, `0` reg.), **`20/20` `Rec=0`**, **`20/20` `wc=0`**, `75.9 s` avg, `0` LV |
| `compact_audit` (`CW` cls/RL/sensed · `adv-yaw` cls/RL · `enf-align` cls · `guide_4pack` cls) · `round_8_5in` | `100–109` (70 total) | **`70/70` (100%)** | **`70/70` (100%)** | **`322.5–390.0`** | CW `classical` (`71.7 s`) / `rl` (`59.8 s`) / zero-oracle `sensed` (`72.3 s`) ALL **`10/10` perfect `390.0/390` (`90/90` combined CCW+CW `390.0/390` across all 3 controllers!)**; `enf-align` **`10/10` `390.0/390`** (`12` LV); `adv-yaw` classical **`375.0/390`** (`+2.5` via post-nudge ultra-tight corridor recovery on `seed=101`, `10/10` `wc=0`, `0` reg.) & **RL `377.5/390` (`10/10` `wc=0`, `0` reg., `390.0` median)**; `guide_4pack` **`10/10` Exch** (`322.5/390`, `+37.7` vs `10 in`, `2/10` `390/390`) |
| `noise_audit` (`nominal` / `bench_conservative` / `harsh_floor`) · `round_8_5in` (`classical` & `sensed_recovery`) | `100–109` (40 total) | **`40/40` (100%)** | **`40/40` (100%)** | **`390.0` / `385.0`** | Classical **`30/30` perfect `390.0/390`** across all 3 noise tiers (`74.7–90.5 s`, `0` LV); zero-oracle `sensed_recovery` + `bench_conservative`: **`8/10` `390/390` (`390.0` median, `385.0/390` mean, `+10.0` via noisy ToF front-face debiasing & overlap merge on `seeds 103, 109`, `0` reg., `10/10` `Rec=0`, `10/10` `wc=0`)** |
| `ccw-line-sq-adv-align` · `single_plush` · `classical` (`square_10in`) | `100–119` (20) | `20/20` (100%) | `20/20` (100%) | `321.8/390` | `0` recoveries, `4/20` perfect `390/390`, `5/20` `wc=0`, Box 1 south-wall safe |
| `ccw-line-sq-adv-align` · `single_plush` · `rl_single_plush_policy` (`square_10in`) | `100–119` (20) | `20/20` (100%) | `20/20` (100%) | `320.8/390` | Trained on disjoint seeds `0..5`; `0` recoveries, `6/20` `wc=0`, `3/20` `390/390` |
| `ccw-line-sq-adv-align` · `single_plush` · `sensed_recovery` (`square_10in`) | `100–119` (20) | `20/20` (100%) | `20/20` (100%) | `314.5/390` | Online ToF `VehicleMap` + 4-state EKF (`17/20` zero recoveries, `2/20` perfect `390/390`, `320.0` median); CW `100–109` also `10/10` DONE (`314.5/390`, `1/10` `390/390`, `81.1 s` avg) |
| `ccw-line-sq-adv-align` · `single_plush` · `round_10in` + `roller_scoop` (`classical`) | `100–109` (10) | `10/10` (100%) | `10/10` (100%) | `343.5/390` | `0` recoveries, `9/10` zero-wall-contact (`5/5` `wc=0` on `100–104`) |
| `ccw-line-sq-adv-align` · `single_plush` · `round_10in` + `roller_scoop` (`rl_single_plush_policy` zero-shot) | `100–109` (10) | `10/10` (100%) | `10/10` (100%) | `361.0/390` | `202 mm` profile + lap-boundary live-plush replanning: `10/10` `Rec=0`, `9/10` `wc=0`, `4/10` `390/390` (`61.8 s` avg) |
| `cw-line-sq-adv-align` · `single_plush` · `classical` / `rl_single_plush_policy` | `100–109` (10 ea) | `10/10` / `9/10` | `10/10` / `9/10` | `326.0` / `275.5` | Tangential CW entry/pit routing (zero 180° west-channel U-turns; RL zero-shot `302.2/390` & `61.1 s` avg on 9/10 DONE, `0` recoveries) |
| `ccw-line-sq-adv-yaw` · `single_plush` · `classical` / `rl_single_plush_policy` | `100–109` (10 ea) | `10/10` / `9/10` | `10/10` / `9/10` | `323.5` / `276.0` | Random-yaw plush cars (`9/10` / `10/10` zero recoveries; `2/10` / `1/10` `390/390`; RL zero-shot `58.4 s` avg on 9/10 DONE) |
| `ccw-gate-sq-adv-align` · `single_plush` · `classical` | `100–104` (5) | `5/5` (100%) | `5/5` (100%) | `323.0/390` | Gate lap model (`0` recoveries, `1/5` `390/390`) |
| `ccw-line-rd-adv-align` & `ccw-gate-rd-adv-align` · `single_plush` · `round_10in` | `100–104` (5 ea) | `5/5` / `5/5` (100%) | `5/5` / `5/5` (100%) | `330.0/390` | `10/10` zero-wall-contact (`wc=0`), `0` recoveries |
| `ccw-line-sq-enf-align` *(placeholder)* · `single_plush` · `classical` | `100–109` (10) | `10/10` (100%) | `10/10` (100%) | `309.5/390` | `4/10` zero line violations (`16` total across 10 seeds — geometric lower bound, down from `35` → `23` → `20` → `16`); RL zero-shot `5/5` (`303.0`) |
| `ccw-line-sq-adv-small` *(placeholder)* · `world_default` · `classical` | `100–104` (5) | `5/5` (100%) | `5/5` (100%) | `280.0/390` | `8.0 × 4.0 in` toys |
| `ccw-line-sq-adv-align` · `guide_4pack` (`8.55×8.2 in`) · `classical` | `100–119` (20) | `20/20` (100%) | `20/20` (100%) | `284.8/390` | Stress case (oversized 4-pack boxes — up from `19/20`, `266.0`); CW `5/5` DONE (`280.0/390`) |
| `ccw-line-sq-adv-align` · hardware & lumber variants (`202 mm` track, `50:1` motor, `1×2` edge/`0.75 in` walls, `1×2` flat divider) | `100–104` (5 ea, 20 total) | `20/20` (100%) | `20/20` (100%) | `316.0–329.0` | `0` recoveries across all 20 runs (`202 mm` mule track `329.0`, `50:1` `329.0`, `1×2` edge+`0.75 in` walls `319.0`, `1×2` flat divider `316.0`) |

## Dual WebAssembly & Desktop Builds + Local Verification

`arena_sim/tools/export_all.sh` uses SHA-256-pinned **Godot 4.7.2-stable** and **`@mujoco/mujoco@4.1.0`** (`arena_sim/project/tools.lock.json`) to export:
- **Web (`arena_sim/dist/web/`):** Dual `Web_MT` (Multi-Threaded WASM via `coi-serviceworker.js` with `sessionStorage` 1-reload guard) + `Web_ST` (Single-Threaded WASM-SIMD for iOS/iPadOS Safari and storage-blocked browsers) + lazy self-hosted `@mujoco/mujoco@4.1.0` WASM worker.
- **Desktop Native:** `dist/linux/arena-sim.x86_64`, `dist/windows/arena-sim.exe`, `dist/macos/arena-sim.zip`.

Run the complete local verification stack from the repository root:

```bash
# 1. Synced catalog, benchmark runner, Pico 2 firmware parity, deck exporter, MJCF benches, and RL trainer tests
python3 -B arena_sim/tools/sync_repo_data.py --check --offline
python3 -B -m unittest arena_sim/tools/test_sync_repo_data.py arena_sim/tools/test_benchmark_suite.py arena_sim/tools/test_firmware_parity.py arena_sim/tools/test_export_compact_deck.py arena_sim/tools/test_mission_log_parity.py -v
uv run --with "mujoco>=4.1,<5" python -B -m unittest arena_sim/tools/test_train_modular_rl.py -v
uv run arena_sim/soft_contact/verify_mjcf.py --check

# 2. Godot 4.7.2 headless import & all 9 GDScript test suites
GODOT_BIN="$(bash arena_sim/tools/install_godot.sh)"
bash arena_sim/tools/install_mujoco_wasm.sh
"$GODOT_BIN" --headless --path ./arena_sim/project --import --quit
"$GODOT_BIN" --headless --path ./arena_sim/project --script res://tests/run_tests.gd

# 3. Export Web + Desktop targets and run 3-pass real-Chromium Playwright E2E verifier
bash arena_sim/tools/export_all.sh --target all --skip-import
./arena_sim/dist/linux/arena-sim.x86_64 --headless --quit-after 3
node arena_sim/tools/verify_web.cjs --dist arena_sim/dist/web --shots-dir arena_sim/dist/web-verify-screenshots

# 4. Full existing repository gate (Node + artifact verifiers + Python)
node tools/check-all.js
```

## Open-Source Credits

- **IEEE SoutheastCon 2027 Hardware Competition Organizers:** V3.0 manuals, June 2026 CAD clearances, and spare-tire specifications (`sources/`).
- **Pololu Corporation:** Published `#4754` (`37D × 70L mm`, `12 V`, `150 RPM`, `27 kg·cm`) motor specifications (`docs/motor-dimensions-published.md`).
- **Godot Engine `4.7.2-stable`** (MIT) & **Godot Jolt Physics** (MIT) — 3D simulation, rendering (`forward_plus` / `gl_compatibility`), and 120 Hz rigid-body physics.
- **MuJoCo `4.1.0`** & **`@mujoco/mujoco@4.1.0` WASM** (Apache-2.0) — MJCF soft-contact elastomer & traction verification in Python and in-browser Web Worker.
- **Blender `4.0.2`** (GPL) — headless procedural `.glb` asset generation, LODs, and vertex AO baking.
- **AprilTag 3 (`tagStandard41h12`)** (BSD-2-Clause) — procedural pit-box fiducial textures (`IDs 1–3`).
- **`coi-serviceworker`** (MIT, inspired by Guido Zuidhof) — Cross-Origin Isolation Service Worker for static GitHub Pages `SharedArrayBuffer` support.
- **Playwright & Chromium, Python 3.12, `uv`, Node.js** — automated headless, native, and 3-pass WebAssembly verification.
