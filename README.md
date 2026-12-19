# IEEE SoutheastCon 2027 Stock Car Race robot

> **Launch Live 3D Arena Simulator:** **[https://dylanstechmann.github.io/roboticThingAvoidance/](https://dylanstechmann.github.io/roboticThingAvoidance/)**
>
> Interactive Godot 4.7.2 + deterministic single-thread Jolt Physics (`worker_pool/max_threads=1`) + 26-asset Blender PBR + lazy MuJoCo 4.1.0 WASM hobby & learning build (synthetic simulation — not physically measured or competition-qualified hardware; open organizer questions `QA01`–`QA10` remain unsettled, and compact `round_8_5in` studies are strictly **`QA01`-contingent** under GM1 V3 `R01`'s `12×12×12 in` Start Cube vs `10×10×3 in` min base + `16 mm vs 22 mm` D-shaft hub check). Features: isolated `SubViewport` multi-seed `120 Hz` 3D Jolt sweeps (bitwise repeatable across repeats with `--pin-cores=single`; `41.4%` faster single-seed / `51.4%` faster multi-worker pure-GDScript hot-path slab raycasts & cadence-gated OBB refits) + `80 Hz` (`4×` substepped `2.5D`) `RobotDynamics` browser surrogate with one-click **`Verify Selected Seeds in 120 Hz 3D Jolt`** (`20/20` bitwise CRN parity across `fast_eval_mode`), unrolled scalar Joseph-form analytic EKF (`20°` I2C ToF cone matching, anti-flip yaw recovery with plush-clutter consensus & padded-polygon occlusion guards, live-3D slipped `encoder_delta` + `gate_touch` wiring, contact-heading immunity, reflectance scuff debounce), strict zero-oracle `sensed_recovery` (EKF-projected `VehicleMap` with high-covariance/cap hygiene, onboard-camera blue-tire detection, opt-in zero-oracle VL53L4CD fork-throat `--pocket-sensor`, chassis-scaled `SensorSuite` geometry inside `round_8_5in`, onboard contact/velocity proxies, phase-gated sustained-carry `_world.assigned_box` referee scoring with `0` post-bailout phantom pickups, `QA02` `west_wall` mid-mission tag lock + pit-side transfer & pit-route rebuild, EMA-filtered ToF pit-wall + stalled-in-box `>=83%` `PARK` confirmation with `0` false `<75%` parks and **`20/20 DONE`, `0 LV`** across `guide_4pack 202 mm`, `enf-align 190 mm`, `QA02 west_wall` CW `202 mm`, and `--pico2-loop 190/202 mm`, **`Zero-Oracle Audit`** badge & opt-in **`RL + EKF/ToF`** toggle), **strict `50/50` Virtual E04 bare-floor tire exchange** (`14 mm` pit rails default at boot as an honest `±1.0 in` `G02` rail vulnerability on `fork_and_54mm_gate` at `202 mm`; `beveled_wedge_roller_scoop` `25/25` real rail pickups under `G02 ±1.0 in` & `50/50` E04 bare floor; `bore_mandrel_fork` `50/50` E04 / `20/20` bare floor, plus `Bare-Floor Mandrel 202mm` one-tap profile) + 5 MuJoCo `4.1.0` soft-contact benches (including `bore_mandrel_fork_bench`) synced with live tire overrides, `QA02` Tag Mount / `QA03` Quadrants / `QA08`/R03 (`5.0 s` Switch Hold) & GM1 §4.7.1 3-Match Qualification Card, elliptic friction circle / wheelspin slip / lift stall / thermal telemetry, Virtual E04 DOE (`tools/analyze_e04_v10.py`) & Virtual E02/E03 `.jsonl` download + in-app L/R least-squares motor auto-fit (`tools/bench/fit_motor.py` parity) persisted end-to-end across dynamics/firmware/Save-Vault, byte-exact `RobotConfig`-aware **Pico 2 `RT10` Flash Bundle (`.zip`)** + parity-exact `200 Hz` (`5.0 ms` accumulator) `DriveShaper`/PI loop (`20/20 DONE`, `20/20 Exch`, `0 LV` on `190/202 mm`), **3-view CAD stack-up**, **Reference Ghost** split-deltas, **Counterfactual `Fork Live (K)`** replay forking, mirror-symmetric antithetic **Browser CEM** (`rl-policy/1` & `rl-policy/2` MLP + metadata-driven RL summaries honestly flagging sealed 2D `rl_v2`/`rl_v3_primary` `WAIT_START` stalls), rotated-OBB 2D Tactical Minimap (`M`), 3D-perspective FPV reticle / PiP (`I`), muted-at-boot procedural audio (`U`) + gamepad teleop, lossless custom-config Share URLs (canonical keys + shorthand aliases + asymmetric L/R motor calibration), opt-in `localStorage` vault, dual CLI/browser 9-file Fabrication Pack (`.zip`) with `R01` & D-shaft parity, and deduplicated `./shared/index.pck` (`Web_MT`/`Web_ST`) with dual-runtime offline `coi-serviceworker` cache (verified natively on Linux `x86_64` + headless Chromium; Windows, macOS, and iOS Safari exports not run natively; full guide: [`arena_sim/README.md`](arena_sim/README.md)).

A personal hobby and learning project for the IEEE SoutheastCon 2027 hardware competition (Daytona Beach; hardware matches on April 17, 2027).

Most planning, simulation and software here were developed with AI assistance across many sessions. Analyses run by an AI agent are labeled as agent-run; physical work is only claimed when the owner records it. **Nothing in this repository is a validated competition robot.**

This project is separate from the FAU team's own work. Roles, gates and dates in these documents are planning suggestions, not team decisions.

The preserved historical offline showcase is [`share/Showcase-v13.html`](share/Showcase-v13.html) — the v13 source-evidenced 3D CAD assembly and continuous-joint live contact study. Open it in a modern desktop browser; for iPhone, see `share/HOST-V13.txt`.

## Status — December 19, 2026 (`arena_sim` v19 synthetic wave + preserved November 6, 2026 baseline)

- **Physical work: none yet.** No parts are ordered, no practice field is built, no organizer Q&A answers (`QA01`–`QA10`) are recorded and no robot or Pico 2 board has been physically tested.
- **Rules:** the V3.0 manuals are reviewed. The score model is 390 robot points + 10 publicity. V3.1 (start-flag details) / Appendix F are not publicly posted on the competition site, and open organizer questions `QA01`–`QA10` (`derived/qa-pack-v10/QUESTIONS.md`) remain unsettled.
- **Hardware (design studies only):** a drivetrain test mule (Order A, $177.25 researched) has been checked against Pololu's own CAD. That check found a 7 mm motor-shaft offset that the original mule kit missed. The corrected shaft-down mule deck is drawn in `derived/drivetrain-mule-v10/`, with a drill template, STEP/STL and caliper-driven regeneration; `arena_sim/` also exports a pure-Python/browser printable fabrication pack and a `RobotConfig`-aware Pico 2 `RT10` flash bundle. Nothing is printed yet, and no competition chassis exists.
- **3D Arena Simulator (`arena_sim/`, `v15` agent-run synthetic wave):** Godot `4.7.2-stable` + deterministic single-thread Jolt Physics (`worker_pool/max_threads=1`, `120 Hz`, bitwise repeatable across multi-repeat sweeps with `--pin-cores=single`), 26 procedural Blender `4.0.2` PBR `.glb` assets (`1.83 MiB / 5.00 MiB` cap, including `beveled_wedge_scoop` & `bore_mandrel_assembly`, zero vendor STEP/STL/F3D imports), and 5 MuJoCo `4.1.0` soft-contact focus benches (native Python + lazy browser WASM, adding `bore_mandrel_fork_bench` with `+78.2 mm` nominal bare-floor lift and 4 isolated hazard alarms). All `v13`–`v15` evaluations below are **agent-run synthetic simulations** (reserved seeds `100–119` unless noted; full table and reproduction commands in [`arena_sim/README.md`](arena_sim/README.md)):
  - **Zero-oracle full-mission stress matrix (`sensed_recovery`, no `--pocket-sensor`):** unrolled scalar Joseph-form analytic EKF, EKF-projected `VehicleMap`, onboard-camera blue-tire detection, phase-gated sustained-carry referee scoring (`0` post-bailout phantom `+40` pickups), and stalled-in-box `>=83%` `PARK` confirmation (`0` false `<75%` parks) reach **`20/20 DONE`, `20/20` physical exchange, `0 LV`** on `square_10in` across `enf-align 190/202 mm`, `cw-align 190/202 mm`, `guide_4pack 202 mm`, `QA02 west_wall` CCW/CW `202 mm`, `harsh_floor 202 mm` (solo and `+ I2C + Scuff + QA08 flag_lower`), `bench_conservative + I2C + Scuff 202 mm`, and `--pico2-loop 190/202 mm`; with chassis-scaled `SensorSuite` geometry kept inside `round_8_5in` (`<= 4.25 in`), `QA01`-contingent compact studies also reach **`20/20 DONE`, `20/20` Exch, `0 LV`** (`190 mm --sensed-rl` and `202 mm + compliant_roller_scoop`).
  - **Bare-floor & rail tire handling:** deterministic `200`-trial Virtual E04 DOE (`4 × 50` offset/repeat trials) passes strict `50/50` acquire/retain/release on `0 mm` bare floor for `beveled_wedge_roller_scoop` and `bore_mandrel_fork` (`beveled_wedge_roller_scoop` also reaches `20/20` bare-floor on `100–119` and `25/25` `14 mm`-rail real pickups [`20/20` reserved `100–119` + `5/5` dev `120–124`] under `G02 ±1.0 in`; `bore_mandrel_fork` reaches `20/20` bare floor on `100–119` under `G02 ±1.0 in`). Negative controls are retained honestly: `fork_and_54mm_gate` still binds mechanically on `14 mm` rails under unmapped `G02 ±1.0 in` shifts (`8/20` phys reserved `100–119`, `13/30` phys dev `120–149`; opt-in zero-oracle VL53L4CD fork-throat `--pocket-sensor` yields `20/20 DONE` / `8/20` phys reserved and `30/30 DONE` / `14/30` phys dev, and E04 `31/50` rails / `9/50` bare floor), and the sealed 2D catalog policies (`rl_v2_policy` / `rl_v3_primary_policy`) stall `0/5` (`100–104`) at `WAIT_START` in 3D Jolt.
  - **Compliance, dual exporter parity & verification boundary:** `square_10in` passes the GM1 V3 `R01` `10×10×3 in` minimum lower base gate, whereas compact `round_8_5in` (`8.5 in`) studies remain strictly **`QA01`-contingent**; both the Python CLI exporter (`arena_sim/tools/export_compact_deck.py`, including `--preset square_10in_bare_floor`) and browser 9-file fabrication pack (`hardware_bridge.gd`) emit identical `r01` dual gates and `16 mm` (published Pololu `#4754`) vs `22 mm` (historical STEP) `d_shaft` hub checks matching `RobotConfig.evaluate_gates()`. Verified natively on Linux `x86_64` + headless Chromium (`Web_MT`/`Web_ST`); native Windows, macOS, iOS Safari, and physical robot/Pico 2 hardware remain unverified.
  - **Colab GPU curriculum RL (`rl_mlp_sensed_pico2_policy`), end-to-end Pico 2 `mission_v2.py` & bench sim-vs-real comparator (`v16`):**
    - Extended `arena_sim/tools/train_modular_rl.py` with `--init-policy`, `--init-std`, `--mix-regimes`, and 3-stage `--curriculum`, and added dual PyTorch CUDA (Triton-compiled) / NumPy CPU vectorized trainer `arena_sim/tools/colab_rl_trainer.py`. An agent-run Colab `NVIDIA L4` 3-stage curriculum `rl-policy/2` MLP-6 (`18 → 6 → 2` `tanh`, `128` weights, trained on disjoint seeds `0..5`) was promoted as an additive selectable controller **`rl_mlp_sensed_pico2_policy`** (`arena_sim/project/data/rl_mlp_sensed_pico2_cem.json`, wired into `MissionController`, `HudWorldTab`, `?ctrl=rl_mlp_sensed_pico2_policy`, and `RlInspectorPanel`'s live analytical MLP Jacobian bars). In deterministic `120 Hz` Jolt (`worker_pool/max_threads=1`, `--pin-cores=single`, held-out seeds `100–119`, `single_plush`, `--sensed-rl`), this single MLP reached **`231/240 DONE` (`96.25%`) and `0 LV`** across all 12 regimes spanning both `square_10in` (`202 mm` R01-PASS: `20/20` on `nom`, `20/20` / `310.0` on `--pico2-loop` [`+72.4` pts], `20/20` / `279.1` on `--pico2-loop --g02-tol 1.0` [`+50.0` pts], `20/20` / `0 LV` on `enf-align` [vs `5 LV`]) and zero-shot `round_8_5in` (`190 mm` `QA01`-contingent: `20/20` / `347.8` on `--pico2-loop` [`+261.8` pts vs bundled `2/20`], `17/20` / `295.1` on `--pico2-loop --g02-tol 1.0` [`+183.2` pts], `19/20` / `319.5` on `cw-align --pico2-loop`, `20/20` / `0 LV` on `enf-align`) vs `178/240 DONE` (`6 LV`) for bundled linear policies. Bundled fast-nominal linear presets (`rl_single_plush_cem.json` `64.4 s`, `rl_compact_8_5_cem.json` `65.5 s`) remain unchanged because warm-started mixed-regime linear candidates still traded nominal cruise speed (`97.8–110.4 s`, full 51-cell A/B table in [`arena_sim/README.md`](arena_sim/README.md)).
    - Added sealed-manifest-safe, MicroPython-RP2350-lint-clean `firmware/pico2/mission_v2.py` (`RouteTrackerV2`, `MissionSupervisorV2`, `MissionLogV2`, `eval_rl_policy_v2`, `MissionSessionV2` composing `CalibratedRunner` + `EstimatorBoardV2` + `MissionDriver` + `route_store.load`) verified via `firmware/host_tests/test_mission_v2.py` and a live **Godot `pico2_flash_bundle.zip` → `mission_v2.py` → `telemetry-v1` + `mission-log-v1` → Godot `MatchReplay`** round-trip test in `arena_sim/tools/test_firmware_parity.py` (synthetic host execution — not flashed on physical Pico 2 hardware).
    - Added bench telemetry sim-vs-real comparator CLI `arena_sim/tools/compare_bench_telemetry.py` (+ `test_compare_bench_telemetry.py`) fitting L/R `motor-calibration/v1` with `tools/bench/fit_motor.py` parity, quantifying steady-state & full-trace RPM residual reduction through `CalibratedRunner`, integrating E03 drive odometry (including straight vs `360°` spin yaw-drift segmentation and optional `--reference-yaw-deg` track-width fit), and emitting `caliper-bench/1` JSON verified in live Godot `HardwareBridge.parse_caliper_or_bench_json()`.
  - **CI/E2E hardening, firmware bring-up preflight, bare-floor RL pairing & fast-Pareto MLP study (`v17`, agent-run synthetic):**
    - Extracted `MissionRlPolicy` (`sim_core/mission/mission_rl_policy.gd`) and `MissionPico2Loop` (`sim_core/mission/mission_pico2_loop.gd`) from `mission_controller.gd` (`-418` net lines), wired `tools/micropython_lint.py firmware/pico2`, `test_colab_rl_trainer.py`, and `test_compare_bench_telemetry.py` into `.github/workflows/arena-sim-ci-pages.yml`, and extended `arena_sim/tools/verify_web.cjs` to exercise `rl_mlp_sensed_pico2_policy` (live analytical MLP-6 Jacobian inspection and `?ctrl=rl_mlp_sensed_pico2_policy` URL round-trip) in WebAssembly.
    - Added opt-in MicroPython-lint-clean `rl_policy_sim_export.py` export in `hardware_bridge.gd` (preserving the default 10-entry Pico 2 Flash Bundle ZIP; verified `< 1e-6` live Godot↔`mission_v2.eval_rl_policy_v2` parity in `test_firmware_parity.py`), strictly additive `firmware/pico2/preflight_v2.py` bench bring-up verifier + host tests (synthetic host verification only — not run on physical Pico 2 hardware), and L/R asymmetry `%` + deadband display in `HudPartsTab`.
    - Paired the promoted `rl_mlp_sensed_pico2_policy` with bare-floor mechanisms in deterministic `120 Hz` Jolt (`square_10in 202 mm`, `G02 ±1.0 in`, `--sensed-rl`, seeds `100–119`): `beveled_wedge_roller_scoop` reached **`20/20 DONE / 20/20 Exch / 299.75 / 0 LV`** on `0 mm` bare floor (`18/20` under `--pico2-loop`, `19/20 DONE / 20/20 Exch / 296.25` on `14 mm` rails `--pico2-loop`) and `bore_mandrel_fork` reached **`19/20 DONE / 19/20 Exch / 293.50 / 0 LV`** (`19/20 DONE / 18/20 Exch / 285.35` under `--pico2-loop`), vs baseline `fork_and_54mm_gate` negative control (`1/20` Exch on `0 mm` bare floor). Added opt-in `--speed-bonus-scale` to `train_modular_rl.py` / `colab_rl_trainer.py` and benchmarked two Colab `NVIDIA L4` fast-Pareto candidates (`v17_mlp6_fast`, `v17_mlp8_fast`) in paired-CRN `120 Hz` Jolt: `v17_mlp8_fast` cut nominal time in half (`56.6 s`, `20/20`) but degraded under `--pico2-loop` (`12/20`) and `pico2+G02` (`4/20`), and `v17_mlp6_fast` gained `3.0–4.0 s` on `nom`/`pico2`/`cw_pico2` but regressed to `15/20` on `pico2+G02` with `2 LV` on `enf-align`; under the strict non-regression/`0 LV` gate, the verified `v16` `rl_mlp_sensed_pico2_cem.json` weights were retained in `v17` (full tables in [`arena_sim/README.md`](arena_sim/README.md)).
  - **Modular refactor, RL Flash Bundle UI, Virtual Bench Preflight, closed-loop `RlPolicyTrackerV2` & LV-guarded MLP-6 promotion (`v18`, agent-run synthetic):**
    - Extracted `MissionSurrogate2D` (`sim_core/mission/mission_surrogate_2d.gd`, `-387` net lines from `mission_controller.gd`) and `HardwareBridgeVirtualBench` (`sim_core/hardware_bridge_bench.gd`, `-618` net lines from `hardware_bridge.gd`) with verified bitwise `120 Hz` Jolt parity (`231/240`, `0 LV` vs `v16` baseline before policy promotion).
    - Wired opt-in **`Include Active RL Policy (rl_policy_sim_export.py)`** checkbox in `Save & RL` (default `false` preserving the 10-entry Pico 2 Flash Bundle ZIP; exposed via `window.__ARENA_SIM__.exportPico2FlashBundleZipBase64(includeRlPolicy)`), one-click **`Run Virtual Bench Preflight`** in `Swap Parts` (`HardwareBridge.run_virtual_bench_preflight` / `window.__ARENA_SIM__.runVirtualBenchPreflight`), and MicroPython-RP2350-lint-clean closed-loop **`RlPolicyTrackerV2`** + `MissionSessionV2(..., rl_policy=None)` in strictly additive `firmware/pico2/mission_v2.py` — verified in synthetic host tests from a live Godot 11-entry RL Flash Bundle ZIP through `preflight_v2` (`6/6`) → closed-loop `MissionSessionV2(rl_policy=POLICY)` → `telemetry-v1` + `mission-log-v1` → Godot `MatchReplay` (synthetic host simulation only — not flashed on physical Pico 2 hardware).
    - Added opt-in `--lv-penalty` (default `3.5`) and `--worst-regime-weight` (default `0.35`) to `train_modular_rl.py` / `colab_rl_trainer.py` and evaluated two gentle warm-start Colab `NVIDIA L4` MLP-6 candidates (`--init-std 0.08`, `--lv-penalty 15.0`, `--worst-regime-weight 0.70`, `pop=256`, `24 gens`, disjoint seeds `0..5`) in paired-CRN `120 Hz` Jolt (`worker_pool/max_threads=1`, `--pin-cores=single`, held-out seeds `100–119`, `--sensed-rl`). Candidate `v18_lvguard` passed the strict non-regression/`0 LV` gate — improving `rl_mlp_sensed_pico2_policy` from `231/240` (`19` P390, `307.43` mean, worst regime `17/20`) to **`235/240 DONE (97.92%, +4)`**, **`27` perfect `390/390`s (`+8`)**, **`314.14` mean score (`+6.71`)**, **`0 LV`** across all 12 regimes (including `118/120`, `338.75`, `27` P390 zero-shot on `QA01`-contingent `round_8_5in 190 mm`), lifting the worst-regime floor to **`18/20`**, and raising bare-floor `0 mm` `beveled_wedge` (`pico2+G02`) to **`19/20` (`288.50`, `0 LV`, `+16.25` pts)** — and was promoted into `arena_sim/project/data/rl_mlp_sensed_pico2_cem.json`. Candidate `v18_barefloor` (`0 mm` rail training) hit `20/20` (`302.00`, `0 LV`) on bare-floor `beveled_wedge` but incurred `1 LV` on `sq202 enf-align` (`18/20`) and dropped to `16/20` on `sq202 pico2+G02`, so it was not promoted (full A/B tables in [`arena_sim/README.md`](arena_sim/README.md)).
  - **Additive `main_v2.py` entrypoint, `pico2_bundle_cli.py`, monolith extraction, preflight badges & multi-chassis RL flags (`v19`, agent-run synthetic):**
    - Added strictly additive, idle-on-boot, MicroPython-RP2350-lint-clean **`firmware/pico2/main_v2.py`** (unifying `preflight_v2`, `CalibratedRunner` E02/E03, and `MissionSessionV2` in `"route"` or closed-loop `"rl"` mode while leaving sealed Nov 6 `firmware/pico2/main.py` untouched), fixed `preflight_v2.py` HAL parity for real `PicoHal`/`FakeHal` methods (`estop_active`, `battery_v`, `poll_encoders`, `set_enabled`), and added pure-stdlib pre-flash dry-run verifier CLI **`arena_sim/tools/pico2_bundle_cli.py`** (+ `test_pico2_bundle_cli.py` wired into CI and `firmware/host_tests/test_main_v2.py`, synthetic `FakeHal` verification only — not flashed on physical Pico 2 hardware).
    - Extracted **`MissionSensorPipeline`** (`sim_core/mission/mission_sensor_pipeline.gd`, `-936` net lines dropping `mission_controller.gd` to `2,973` lines) and **`HardwareBridgeCadExport`** (`sim_core/hardware_bridge_cad.gd`, `-873` net lines dropping `hardware_bridge.gd` to `1,385` lines), verified byte-for-byte identical across `10/10` CAD/ZIP SHA-256 hashes and `100/100` `120 Hz` Jolt episodes across 5 decisive regimes.
    - Surfaced structured per-check Virtual Bench Preflight badges (`BUS`/`ESTOP`/`MOTORS`/`TOF`/`ROUTES`/`RL`) in `HudPartsTab` + `get_diagnostics().virtual_preflight` / `virtualPreflight` JS bridge state, live `10`-vs-`11` Flash Bundle file counts in `HudSaveRlTab`, and extended `verify_web.cjs` Pass 3.
    - Added opt-in `--also-configs` and `--mix-bare-floor` multi-chassis co-training flags to `arena_sim/tools/colab_rl_trainer.py` (+ `test_colab_rl_trainer.py`). With Colab's active GPU slot occupied by an unrelated session (left untouched), two local CPU warm-start MLP-6 candidates (`v19_sweetspot` `pop=32`, `v19_multichassis` `pop=24`) were benchmarked in 5-regime `120 Hz` Jolt triage: `v19_multichassis` cut finish times by `11.8–14.4 s` and improved `sq202_pico2_g02` (`19/20`, `111.6 s`, `0 LV`), but both low-population CPU runs incurred `2–4 LV` on `sq202 enf-align`, so under the strict non-regression/`0 LV` gate the verified Colab `L4` `v18_lvguard` weights (`235/240`, `27` P390, `0 LV`, `314.14`) are **retained unchanged** (full table in [`arena_sim/README.md`](arena_sim/README.md)).
- **Preserved November 6, 2026 software baseline (sealed `software/`, `firmware/`, `derived/`, all simulated):** the sealed v10 Python/firmware stack remains intact and checked by `node tools/check-all.js`. Whole missions chain the supervisor, mission driver, route files, path tracker, pose estimator and the firmware's control loop on a corrected drivetrain model, and all 91 evaluation missions finished and parked (`derived/full-mission-v10/`).

  **Sensing and estimation (Tracks 1–2):** the AprilTag (pit box) and start flag are sensed through camera models in an opt-in mission subclass, vehicle contacts are attributed by phase (`derived/avoid-v12/`), and the EKF estimator has a firmware port (`firmware/pico2/estimator.py`) that matches the host filter. The avoid-v12 sweep finds the binding constraint is the 10 in robot envelope against guide-size vehicles — no blend timing made a run contact-free — not the planner.

  **Reinforcement learning (Track 3):** an RL-vs-classical harness (`derived/rl-v1/`) and the first trained policy (`derived/rl-v2/`). A 38-weight linear policy trained by the cross-entropy method on seeds 0–3 completes 20/20 2D v10 evaluation missions (mean score-like 240.75 vs the classical 267.75, with about half the vehicle-contact steps). It is not matched to a physical robot.

  **Known limits (sealed v10 Python/firmware stack):** the base v10 Python model tells the robot the vehicle positions; a sensed subclass sees only an assumed-size near face. The lap line is modeled but not wired into the v10 route, the board estimator is not wired into `main.py`, and nothing has run on a board. Parameters are placeholders until bench and field measurements replace them.

  The older v9 simulator (`software/mission_v9.py`) stays frozen. Its nominal runs have no obstacles, its obstacle stand-in is about half size, and its 20 seeds are 3 deterministic runs.

## Start here

| To... | Open |
|---|---|
| Run the live hosted 3D Arena Simulator (Godot 4.7.2 + Jolt + MuJoCo 4.1.0 WASM) | <https://dylanstechmann.github.io/roboticThingAvoidance/> (local build/verification guide: [`arena_sim/README.md`](arena_sim/README.md)) |
| See the latest source-evidenced parts and live contact study | `share/Showcase-v13.html` (offline, self-contained; guide: `robot-studio-v13/README.md`) |
| Open the v13 showcase on an iPhone | Host it once at a public static URL and share that link; iOS Files/Mail previews do not run the 3D studio (`share/HOST-V13.txt`) |
| Review the v13 mechanical blockers and actual validation outcomes | `docs/mechanical-readiness-v13.md` |
| See everything on the earlier shareable page | `share/Showcase-v10.html` (arena, parts, physics, simulation — offline, self-contained) |
| See the plan, gates and dates to April | `BACKCAST-2026-11.md` |
| Build the practice field | `derived/practice-field-v10/` (materials, layout coordinates, as-built template), from the organizer CAD in `derived/organizer-cad-v10/` |
| Build the drivetrain mule | `derived/drivetrain-mule-v10/` (shaft-down deck, risers, fit report, inspection templates) |
| Prepare the first bench session | `firmware/README.md` (Pico 2 MicroPython skeleton, not yet flashed) and `firmware/ORDER-B-BENCH-KIT.md` |
| See which sensors keep the robot localized (simulation) | `derived/estimation-v10/README.md` (agent-run, synthetic) |
| Rerun a mission log through the estimator | `tools/replay-log.py`, with the format in `schemas/mission-log-v1.json` |
| See what the drivetrain can do, and what limits it (simulation) | `derived/envelope-v10/README.md` (agent-run, synthetic) |
| See how the firmware follows routes, and which line to take past vehicles (simulation) | `derived/maneuver-v10/README.md` (agent-run, synthetic), with route tables in `route-library.json` |
| See whole simulated missions, from the route files the board would use | `derived/full-mission-v10/README.md` (agent-run, synthetic) |
| Watch one simulated mission | `share/Mission-Replay-v10.html` (offline; `tools/demo-mission-v10.py` runs another in seconds) |
| Know whether obstacles can be passed | `derived/passability-atlas-v10/README.md` (agent-run geometry; vehicle size decides it) |
| See lap times, contact rates and expected score over random layouts | `derived/lap-study-v10/README.md` (agent-run, synthetic) |
| Build a full-size mockup and sizing box | `derived/competition-mockup-v10/README.md` |
| Test tire pickup concepts | `derived/tire-fixture-v10/` (1:1 target, DOE sheets, `tools/analyze_e04_v10.py`) |
| Post the official Q&A questions | `derived/qa-pack-v10/QUESTIONS.md` and `PASTE.md`; record answers in `qa/answers-ledger.json` |
| Prepare the Dec 13 concept review | `derived/club-update-v10/CDR-PREP.md` |
| Read the short club summary | `derived/club-update-v10/CLUB-UPDATE.md` (corrections and next two weeks) and `derived/club-package-v9/CLUB-PRESENTATION.md` |
| See the FAU concept table updated to V3 | `derived/club-update-v10/SECTION-4.1-UPDATE.md` (PDF beside it) |
| Understand status and lineage | `PROJECT-STATUS.md` |
| Check rules and numbers | `CURRENT-RULES-2026-10-29.md`, `VERIFIED-FACTS.md` + `VERIFIED-FACTS-ADDENDUM.md`, `ERRATA-2026-11.md` |
| View the robot and field in 3D, offline | `share/Robot-Studio-v8.html` (guide: `derived/robot-studio-v8/README.md`) |
| Read older announcements and the October plan | `HISTORY.md` |

## AI orchestration

The repository includes a small local orchestration harness for routing narrowly scoped engineering tasks to external AI providers and recording advisory evidence.

- Guide: `docs/ai-orchestration.md`
- Tool: `tools/ai-orchestrate.js`
- Tasks: `derived/ai-orchestration/tasks.json`
- Evidence: `derived/ai-orchestration/evidence/`

Everything produced by this harness is labeled agent-run and advisory. It is not owner-reviewed engineering evidence until the owner explicitly marks it reviewed.

The harness never stores API credentials. Provider keys are loaded automatically from `~/.config/ai-keys.env` or from environment variables named in `derived/ai-orchestration/registry.json`.

The registry covers every provider family in the key store: chat/review, web search (Exa, Brave, Jina, Firecrawl), page read, scholarly search (OpenAlex, Semantic Scholar, CORE, PubMed, ORCID), and registered-but-not-live runtimes. Automatic selection prefers the cheapest suitable live provider per task (`cost_rank`), prompts over the token budget are compacted into a digest before the run (default 12,000 tokens, far below 200k-token context windows), and each output can be owner-reviewed with `--review --status accepted|rejected`.


## Sharable showcase release habit

When a new one-file showcase is ready, follow this recurring habit so the GitHub front page always shows the latest showable HTML at the top, before the status detail:

1. Produce or refresh the one-file HTML (for v13: `node tools/build-showcase-v13.js`).
2. Run the focused v13 tests plus `node tools/check-all.js`.
3. Put the new HTML in `share/` (e.g. `share/Showcase-v13.html`) and keep earlier pinned showcase HTML files unchanged.
4. Keep the live GitHub Pages simulation link (`https://dylanstechmann.github.io/roboticThingAvoidance/`) at the top of this README, in the first “Start here” row, and in the GitHub repository's About website URL, while pointing the preserved offline showcase line at the latest file in `share/`.
5. Run `secrets-guard --staged`, commit, and push to `main`.
6. Desktop reviewers open the HTML in a browser. iPhone reviewers need a hosted public URL; see `share/HOST-V13.txt`.

## Run the checks

```sh
node tools/check-all.js          # about 5 minutes
node tools/check-all.js --full   # adds a 3-minute reproduction check
```

`check-all` runs:
- the Node test suite;
- every `tools/verify-*.js` artifact verifier;
- the Python suites (CPython 3.12 through uv);
- a check that the run left the working tree unchanged.

It was tested with Node v24.18.1, uv 0.13 and CPython 3.12.16. It checks software and reproducibility, not robot performance. `npm test` runs only the Node tests.

## Repository map

| Path | Contents |
|---|---|
| `arena_sim/` | Godot 4.7.2 + deterministic single-thread Jolt Physics (`worker_pool/max_threads=1`) + 26-asset Blender 4.0.2 PBR + lazy MuJoCo 4.1.0 WASM 3D arena simulator (agent-run synthetic `120 Hz` Jolt / `80 Hz` `2.5D` surrogate / MuJoCo `4.1.0` evaluations — not physically measured or competition-qualified hardware; verified natively on Linux `x86_64` + headless Chromium; Windows/macOS/iOS Safari not run natively; `QA01`–`QA10` unsettled, `round_8_5in` **`QA01`-contingent** under GM1 V3 `R01`), modular robot configurator + dual `R01` gates & `16 mm vs 22 mm` D-shaft check (matching across CLI & browser fabrication exporters), `50/50` strict Virtual E04 & `0 mm` bare-floor full-match tire exchanges under `G02 ±1.0 in` (`14 mm` rails retained as honest `fork_and_54mm_gate` `G02 ±1.0 in` vulnerability: `8/20` reserved, `13/30` dev; `25/25` real rail pickups on `beveled_wedge_roller_scoop`) + 5 MuJoCo soft-contact benches (including `bore_mandrel_fork_bench`) synced with live tire overrides, unrolled Joseph-form EKF + zero-oracle `sensed_recovery` (ToF pit-wall `PARK` confirmation, camera blue-tire detection, `20°` I2C cone matching, scuff debounce, `Zero-Oracle Audit` & opt-in `RL + EKF/ToF`), GM1 §4.7.1 Qual Card, Virtual E02/E03 `.jsonl` + persisted L/R motor auto-fit, `RobotConfig`-aware Pico 2 `RT10` Flash Bundle (`.zip`) + 9-file Fabrication Pack (`.zip`), `Fork Live (K)`, 3-view CAD Blueprint, antithetic mirror-symmetric Browser CEM (`rl-policy/1` & `rl-policy/2` + honest RL portfolio reporting), muted-at-boot audio (`U`), gamepad, lossless custom Share URLs, opt-in vault, and shared `./shared/index.pck` dual MT/ST WebAssembly + offline `coi-serviceworker` cache |
| `.github/workflows/arena-sim-ci-pages.yml` | CI & GitHub Pages pipeline running Godot/Python/Playwright E2E + `check-all.js` on `main`, `arena-sim-*` wave branches, and PRs, and deploying `arena_sim/dist/web` to GitHub Pages on `main` pushes |
| `derived/<name>-vN/` | Versioned packages. Most are sealed by a `manifest.json` of input and output hashes and checked by `tools/verify-<name>-vN.js`. To change one, add a new version. |
| `tools/` | Generators, verifiers, `check-all.js` |
| `tests/` | Node tests |
| `software/` | Python simulators, estimator, route tools and match logic, with tests |
| `firmware/` | Pico 2 MicroPython skeleton (bench, safety, mission driver, plus additive `v15`/`v16` `runner_cal.py`, analytic Joseph-form `estimator_v2.py`, and end-to-end `mission_v2.py`) with CPython host tests; not flashed |
| `schemas/` | Shared data formats (telemetry v1, mission log v1) |
| `share/` | Showcase page (v10), offline HTML studios (v4–v8) and mission replays (v10) |
| `sources/` | Archived organizer and vendor files with hashes |
| `derived/audits/` | Dated audits, including the November 3 baseline |
| `*-vN.json` (root) | Inputs to the matching packages |
| `SESSION-STATE-*.md` | Dated handoffs |
| `website/` | Older "Road to Daytona" site (separate git history). It still shows V2 scoring and is historical. |

## House rules for people and agents

- **Never edit pinned files**; record corrections in `VERIFIED-FACTS-ADDENDUM.md`, `ERRATA-2026-11.md` or a new package version. Pinned files:
  - `VERIFIED-FACTS.md`, `RULES-AND-SOURCES.md`, `GEOMETRY-AND-CONCEPTS.md`, `STRATEGY-AND-ARCHITECTURE.md`, `RESOURCES-AND-BUDGET.md`, `CURRENT-RULES-2026-10-29.md`;
  - any output listed in a package manifest.

  Sealed manifests pin these, and an edit silently breaks verifiers.
- Run `node tools/check-all.js` after any change, including documentation.
- Keep negative results. Never relax a rule, size or time limit to make a route pass.
- Agents do not buy parts or contact the organizers. Label agent-run work, and claim physical results only from recorded measurements.

## Credits

- **Rules, field and game elements:** the IEEE SoutheastCon 2027 hardware competition organizers. Game Manuals 1 and 2 (V3.0), the arena build guide, the arena Fusion 360 file and the spare-tire CAD/STL are archived with hashes in `sources/`.
- **Drivetrain CAD and data:** Pololu product pages, datasheets and STEP models (`sources/hardware-2026-10-31/`, `sources/hardware-2026-11-01/`, `sources/electrical-2026-10-31/`).
- **Software used:**
  - AprilTag 3, through `pupil-apriltags`;
  - three.js and esbuild for the studios;
  - cascadio and trimesh for STEP conversion;
  - Blender for the field model and procedural `arena_sim` Tier-1 PBR `.glb` pipeline;
  - Godot Engine `4.7.2-stable` and Godot Jolt Physics for the `arena_sim` 3D simulator;
  - MuJoCo `4.1.0` and `@mujoco/mujoco@4.1.0` WASM (Apache-2.0) for the `arena_sim` soft-contact focus benches;
  - `coi-serviceworker` (MIT) for static-host `SharedArrayBuffer` support in `arena_sim`;
  - Playwright with headless Chromium for browser checks;
  - Node.js, Python and uv.
- **AI assistance:**
  - AI coding assistants, including Claude (Anthropic), produced most of the analysis, software and documentation across many sessions.
  - The project history names other assistants for some earlier work.
  - The October 29 drawing transcription used a panel of vision models (Gemini, Qwen, Nemotron, Claude and GPT), listed in `tools/multimodel-vision.py`.

  The owner reviews and decides; agent output is labeled as such.
