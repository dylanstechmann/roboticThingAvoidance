# `arena_sim/soft_contact/` — Verified MuJoCo 4.1.0 Soft-Contact Focus Benches

Self-contained MuJoCo `4.1.0` MJCF focus benches, automated static + physics verification (`verify_mjcf.py`), optional loopback-only desktop Python sidecar (`mujoco_sidecar.py`), and shared JSON specification (`arena_sim/project/data/soft-contact-benches.json`) for `arena_sim`.

> **Personal Hobby / Learning & AI-Assisted Simulation Disclaimer:** Developed as an AI-assisted personal hobby and learning simulation suite for the IEEE SoutheastCon 2027 Stock Car Race. Published Pololu `#4754` values (`12 V`, `150 RPM`, `27 kg·cm`) and organizer June 2026 CAD clearances are digital reference inputs only — not physically measured hardware or competition qualification. Operator force, speed, offset, traction, and curb commands are intentionally unclamped so unsafe inputs expose honest simulated failure alarms.

## Verified MuJoCo `4.1.0` Benches

All five models live under `arena_sim/soft_contact/benches/<bench_id>/model.xml` as 100% self-contained XML (zero external `.obj`, `.stl`, `.png`, or `<include/>` dependencies) so the exact verified XML string embedded in `arena_sim/project/data/soft-contact-benches.json` executes identically across Python `mujoco` `4.1.0` and the lazy browser `@mujoco/mujoco@4.1.0` WASM Web Worker.

| Bench ID | Mechanism & Physical Anchors | Nominal Behavior | Unclamped Overload Hazards |
| --- | --- | --- | --- |
| `tire_acquisition_bench` | Dual inner tines inside `52 mm` pit rails + continuous `54 mm` prismatic front retention gate acquiring `0.08 kg` (`68.18 mm` OD) elastomer tire | `8 N` lift, `4 N` gate, `0 mm` offset acquires & lifts `+54.3 mm` cleanly | `0.4 N` lift → `mujoco_lift_stall`; `28 N` gate pinch → `mujoco_gate_pinch_jam`; `35 mm` offset → `mujoco_tire_drop` |
| `plush_obstacle_contact_bench` | `10 in` (`0.254 m`) bumper contacting deformable multi-body `0.20 kg` plush obstacle in constrained `22.5 in` (`0.5715 m`) corridor | `0.25 m/s` gentle nudge deflects cushion smoothly (`~2.0 N` peak, `< 1 deg` yaw) | `1.0 m/s` off-center slam → `mujoco_plush_wedge_stall` (`~88 N` peak, `~49 mm` compression, `~23 deg` yaw kick) |
| `drivetrain_traction_curb_bench` | 6-DOF 2-wheel + rear caster drivetrain anchored to Pololu `#4754` (`2.648 N·m` stall, `150 RPM`, `80 mm` wheels, `190 mm` track) + adjustable `1 in` divider curb | `0.30 m/s` at `mu = 0.35` tracks smoothly (`slip <= 0.10`, `tip < 2 deg`) | Max torque on `mu = 0.25` → `mujoco_wheel_slip_limit`; `0.95 m/s` into `25.4 mm` curb → `mujoco_chassis_tip_risk` |
| `flat_floor_tire_acquisition_bench` | `0 mm` bare-floor spring-loaded `1.5 mm` beveled-wedge scoop + bore/gate acquiring `0.078 kg` (`68.18 mm` OD × `40.30 mm` ID) hollow annulus TPU tire | `0.22 m/s`, `8 N` lift, `4 N` gate, `mu = 0.65` acquires & lifts cleanly without rails | `mujoco_tire_push_away`, `mujoco_scoop_floor_bind`, `mujoco_lift_stall`, `mujoco_gate_pinch_jam` |
| `bore_mandrel_fork_bench` | `0 mm` bare-floor inverted overhead tapered mandrel (`Ø60 mm` collar, `Ø34 mm` pin) + 3 symmetric `120°` radial elastomer bore-catch shoes engaging `0.078 kg` (`68.18 mm` OD × `40.30 mm` ID) hollow TPU tire | `10 N` lift, `6 N` radial shoe clamp, `0 mm` offset inserts & lifts `+78.2 mm` (`0.0 deg` tilt) cleanly without rails | `24 mm` offset → `mujoco_mandrel_bore_miss`; `30 N` clamp → `mujoco_shoe_overclamp_jam`; `0.4 N` lift → `mujoco_lift_stall`; `0.4 N` clamp → `mujoco_tire_drop` |

## 1. Re-Emit & Verify (`verify_mjcf.py`)

Uses PEP 723 inline dependencies (`mujoco>=4.1,<5`, `numpy>=1.26`):

```bash
# Re-run static audits + MuJoCo 4.1.0 sweeps and regenerate project/data/soft-contact-benches.json
uv run arena_sim/soft_contact/verify_mjcf.py emit

# Deterministic byte-for-byte check (no file writes)
uv run arena_sim/soft_contact/verify_mjcf.py --check
```

## 2. Optional Loopback-Only Python Sidecar (`mujoco_sidecar.py`)

```bash
uv run arena_sim/soft_contact/mujoco_sidecar.py --host 127.0.0.1 --port 8765
```

Security guardrail: `--host` strictly permits only `127.0.0.1`, `localhost`, or `::1` and exits non-zero on any non-loopback address (`0.0.0.0`, LAN, or remote hosts). `MuJoCoBridge.set_sidecar_url()` enforces the same loopback-only allowlist.

## 3. Lazy Browser WASM Worker Contract (`window.__ARENA_SIM_MUJOCO__`)

In web builds, `MuJoCoBridge` stays idle at boot (`workerStarted === false`) and only touches `window.__ARENA_SIM_MUJOCO__` (`loadBench(benchId, xmlText, specJson)`, `stepBench(benchId, cmdJson, substeps)`, `resetBench(benchId)`) when the user activates or steps the Soft-Contact Bench drawer.
