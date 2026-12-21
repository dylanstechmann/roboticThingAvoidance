# Additive Pico 2 (RP2350) hardware-bringup bench preflight verifier.
# Leaves all sealed firmware/pico2/*.py modules and main.py completely untouched.
#
# Runs read-mostly bus/safety/route/policy sanity checks plus a brief, E-stop-gated
# low-duty wheel nudge with unconditional try/finally motor shutoff so wiring
# inversions (swapped encoder polarity, shorted/low bus voltage, stuck ToF channels,
# missing RT10 routes, or malformed RL weights) are caught before floor trials.
#
# Not flashed or validated on physical hardware; synthetic host parity only.
import math

import config
from mission_v2 import eval_rl_policy_v2
import route_store

REQUIRED_ROUTE_NAMES = (
    "enter",
    "lap",
    "to_pit_1",
    "to_pit_2",
    "to_pit_3",
    "exit_pit_1",
    "exit_pit_2",
    "exit_pit_3",
)


def _is_finite(val):
    return not math.isnan(val) and not math.isinf(val)


def _stop_motors_safe(hal):
    for name in ("stop", "coast"):
        fn = getattr(hal, name, None)
        if fn is not None:
            try:
                fn()
            except Exception:
                pass
    set_duty = getattr(hal, "set_duty", None)
    if set_duty is not None:
        try:
            set_duty(0.0, 0.0)
        except Exception:
            pass
    else:
        for side in ("set_left_duty", "set_right_duty"):
            fn = getattr(hal, side, None)
            if fn is not None:
                try:
                    fn(0.0)
                except Exception:
                    pass
    set_enabled = getattr(hal, "set_enabled", None)
    if set_enabled is not None:
        try:
            set_enabled(False)
        except Exception:
            pass


def _estop_is_active(hal):
    for name in ("estop_pressed", "estop_active"):
        fn = getattr(hal, name, None)
        if fn is not None:
            return bool(fn())
    return False


def _read_encoders(hal):
    for name in ("read_encoders", "poll_encoders"):
        read_pair = getattr(hal, name, None)
        if read_pair is not None:
            pair = read_pair()
            return int(pair[0]), int(pair[1])
    enc_l = getattr(hal, "enc_left", None)
    enc_r = getattr(hal, "enc_right", None)
    if enc_l is not None and enc_r is not None:
        read_l = getattr(enc_l, "read", None) or getattr(enc_l, "poll", None)
        read_r = getattr(enc_r, "read", None) or getattr(enc_r, "poll", None)
        if read_l is not None and read_r is not None:
            return int(read_l()), int(read_r())
    return None, None


def _check_battery(hal, v_min=9.0, v_max=14.5):
    reader = None
    for name in ("read_bus_voltage_v", "read_battery_v", "battery_v"):
        reader = getattr(hal, name, None)
        if reader is not None:
            break
    if reader is None:
        return {"name": "battery_voltage", "status": "SKIP", "detail": "no bus voltage reader on HAL"}
    raw = reader()
    if raw is None:
        return {"name": "battery_voltage", "status": "SKIP", "detail": "bus voltage divider not configured on HAL"}
    v = float(raw)
    if not _is_finite(v):
        return {"name": "battery_voltage", "status": "FAIL", "detail": "non-finite bus voltage"}
    if v < v_min or v > v_max:
        return {
            "name": "battery_voltage",
            "status": "FAIL",
            "voltage_v": round(v, 3),
            "detail": "bus voltage %.3f V outside [%.1f, %.1f] V" % (v, v_min, v_max),
        }
    return {
        "name": "battery_voltage",
        "status": "PASS",
        "voltage_v": round(v, 3),
        "detail": "bus voltage %.3f V within nominal window" % v,
    }


def _check_safety_inputs(hal):
    fault_fn = getattr(hal, "driver_fault", None)
    estop_on = _estop_is_active(hal)
    fault_on = bool(fault_fn()) if fault_fn is not None else False
    if estop_on or fault_on:
        reasons = []
        if estop_on:
            reasons.append("estop_pressed")
        if fault_on:
            reasons.append("driver_fault")
        return {
            "name": "safety_latch",
            "status": "FAIL",
            "estop": estop_on,
            "driver_fault": fault_on,
            "detail": "active safety latch blocks drive: " + ",".join(reasons),
        }
    return {
        "name": "safety_latch",
        "status": "PASS",
        "estop": False,
        "driver_fault": False,
        "detail": "E-stop clear and motor driver fault clear",
    }


def _check_encoder_nudge(hal, nudge_duty=0.18, nudge_s=0.12, min_counts=4):
    if nudge_duty <= 0.0 or nudge_s <= 0.0:
        return {"name": "encoder_nudge", "status": "SKIP", "detail": "nudge disabled"}
    if nudge_duty > 0.35:
        nudge_duty = 0.35
    if nudge_s > 0.30:
        nudge_s = 0.30

    l0, r0 = _read_encoders(hal)
    if l0 is None or r0 is None:
        return {"name": "encoder_nudge", "status": "SKIP", "detail": "no encoder reader on HAL"}

    set_duty = getattr(hal, "set_duty", None)
    if set_duty is None:
        return {"name": "encoder_nudge", "status": "SKIP", "detail": "no set_duty(l, r) on HAL"}

    dt = 0.01
    steps = int(nudge_s / dt)
    if steps < 1:
        steps = 1
    sleep_fn = getattr(hal, "sleep_s", None)
    step_fn = getattr(hal, "step", None)
    ticks_us_fn = getattr(hal, "ticks_us", None)
    ticks_diff_fn = getattr(hal, "ticks_diff", None)
    set_enabled_fn = getattr(hal, "set_enabled", None)
    fault_fn = getattr(hal, "driver_fault", None)
    dt_us = int(dt * 1000000)

    aborted = False
    try:
        if set_enabled_fn is not None:
            set_enabled_fn(True)
        for _ in range(steps):
            if _estop_is_active(hal) or (fault_fn is not None and fault_fn()):
                aborted = True
                break
            set_duty(nudge_duty, nudge_duty)
            if step_fn is not None:
                step_fn(dt)
            elif sleep_fn is not None:
                sleep_fn(dt)
            elif ticks_us_fn is not None and ticks_diff_fn is not None:
                t0 = ticks_us_fn()
                while ticks_diff_fn(ticks_us_fn(), t0) < dt_us:
                    pass
    finally:
        _stop_motors_safe(hal)

    if aborted:
        return {
            "name": "encoder_nudge",
            "status": "FAIL",
            "detail": "safety latch asserted during nudge; motors zeroed immediately",
        }

    l1, r1 = _read_encoders(hal)
    dl = int(l1 - l0)
    dr = int(r1 - r0)
    if dl <= 0 or dr <= 0:
        return {
            "name": "encoder_nudge",
            "status": "FAIL",
            "delta_l": dl,
            "delta_r": dr,
            "detail": "non-positive encoder delta (dl=%d, dr=%d); check motor/encoder polarity" % (dl, dr),
        }
    if dl < min_counts or dr < min_counts:
        return {
            "name": "encoder_nudge",
            "status": "FAIL",
            "delta_l": dl,
            "delta_r": dr,
            "detail": "encoder delta below threshold (dl=%d, dr=%d < %d)" % (dl, dr, min_counts),
        }
    ratio = float(dl) / float(dr)
    if ratio < 0.5 or ratio > 2.0:
        return {
            "name": "encoder_nudge",
            "status": "FAIL",
            "delta_l": dl,
            "delta_r": dr,
            "ratio": round(ratio, 3),
            "detail": "severe L/R nudge asymmetry (dl=%d, dr=%d, ratio=%.2f)" % (dl, dr, ratio),
        }
    return {
        "name": "encoder_nudge",
        "status": "PASS",
        "delta_l": dl,
        "delta_r": dr,
        "ratio": round(ratio, 3),
        "detail": "both wheels advanced forward cleanly (dl=%d, dr=%d, ratio=%.2f)" % (dl, dr, ratio),
    }


def _check_tof_bus(hal, max_range_in=72.0):
    reader = getattr(hal, "read_tof_rays", None)
    if reader is None:
        return {"name": "tof_bus", "status": "SKIP", "detail": "no ToF ray reader on HAL"}
    rays = reader()
    if not rays:
        return {"name": "tof_bus", "status": "FAIL", "detail": "ToF reader returned empty array"}
    valid = 0
    bad = []
    idx = 0
    for val in rays:
        if val is None:
            idx += 1
            continue
        fv = float(val)
        if (not _is_finite(fv)) or fv <= 0.0 or fv > max_range_in:
            bad.append(idx)
        else:
            valid += 1
        idx += 1
    if bad or valid == 0:
        return {
            "name": "tof_bus",
            "status": "FAIL",
            "valid_channels": valid,
            "bad_channels": bad,
            "detail": "invalid ToF readings (valid=%d, bad=%s)" % (valid, str(bad)),
        }
    return {
        "name": "tof_bus",
        "status": "PASS",
        "valid_channels": valid,
        "total_channels": idx,
        "detail": "%d/%d ToF channels finite within (0, %.0f] in" % (valid, idx, max_range_in),
    }


def _check_routes(route_dir):
    if route_dir is None or route_dir == "":
        return {"name": "routes", "status": "SKIP", "detail": "no route_dir supplied"}
    base = route_dir.rstrip("/")
    loaded = 0
    missing = []
    for name in REQUIRED_ROUTE_NAMES:
        path = base + "/" + name + ".rt"
        try:
            tbl = route_store.load(path)
            if len(tbl.get("x", ())) < 2:
                missing.append(name + "(empty)")
            else:
                loaded += 1
        except Exception:
            missing.append(name)
    if missing:
        return {
            "name": "routes",
            "status": "FAIL",
            "loaded": loaded,
            "missing": missing,
            "detail": "failed to load RT10 routes: " + ",".join(missing),
        }
    return {
        "name": "routes",
        "status": "PASS",
        "loaded": loaded,
        "detail": "all %d RT10 routes loaded cleanly" % loaded,
    }


def _check_rl_policy(rl_policy):
    if rl_policy is None:
        return {"name": "rl_policy", "status": "SKIP", "detail": "no RL policy supplied"}
    arch = str(rl_policy.get("arch", "linear"))
    hdim = int(rl_policy.get("hidden_dim", 0))
    weights = rl_policy.get("weights", ())
    n_obs = int(rl_policy.get("obs_len", 18))
    if arch == "mlp":
        expected = hdim * (n_obs + 3) + 2
        if hdim < 2 or len(weights) != expected:
            return {
                "name": "rl_policy",
                "status": "FAIL",
                "detail": "MLP weight count mismatch (got %d, expected %d for h=%d)" % (len(weights), expected, hdim),
            }
    else:
        expected = 2 * (n_obs + 1)
        if len(weights) != expected:
            return {
                "name": "rl_policy",
                "status": "FAIL",
                "detail": "linear weight count mismatch (got %d, expected %d)" % (len(weights), expected),
            }
    for wv in weights:
        if not _is_finite(float(wv)):
            return {"name": "rl_policy", "status": "FAIL", "detail": "non-finite RL weight detected"}
    obs_z = [0.0] * n_obs
    obs_l = [0.0] * n_obs
    obs_l[6] = 0.5
    obs_l[7] = 0.4
    obs_l[8] = 0.3
    obs_l[15] = 1.0
    obs_l[16] = 0.5
    v0, w0 = eval_rl_policy_v2(weights, obs_z, arch=arch, hidden_dim=hdim)
    vl, wl = eval_rl_policy_v2(weights, obs_l, arch=arch, hidden_dim=hdim)
    for out_v in (v0, w0, vl, wl):
        if (not _is_finite(out_v)) or out_v < -1.0001 or out_v > 1.0001:
            return {"name": "rl_policy", "status": "FAIL", "detail": "policy output out of bounds"}
    return {
        "name": "rl_policy",
        "status": "PASS",
        "policy_id": str(rl_policy.get("policy_id", "unknown")),
        "arch": arch,
        "hidden_dim": hdim,
        "weights": len(weights),
        "sample_left_ahead": [round(vl, 4), round(wl, 4)],
        "detail": "%s policy (%d weights) finite & bounded" % (arch, len(weights)),
    }


def run_bench_preflight(
    hal,
    cfg=None,
    route_dir=None,
    rl_policy=None,
    nudge_duty=0.18,
    nudge_s=0.12,
    v_min=9.0,
    v_max=14.5,
):
    """Run additive hardware-bringup bench preflight checks with unconditional motor shutoff."""
    _ = cfg if cfg is not None else config
    checks = []
    _stop_motors_safe(hal)
    try:
        bat = _check_battery(hal, v_min=v_min, v_max=v_max)
        checks.append(bat)
        saf = _check_safety_inputs(hal)
        checks.append(saf)
        if saf["status"] == "PASS" and bat["status"] != "FAIL":
            checks.append(_check_encoder_nudge(hal, nudge_duty=nudge_duty, nudge_s=nudge_s))
        else:
            checks.append({
                "name": "encoder_nudge",
                "status": "SKIP",
                "detail": "skipped because safety_latch or battery_voltage failed",
            })
        checks.append(_check_tof_bus(hal))
        checks.append(_check_routes(route_dir))
        checks.append(_check_rl_policy(rl_policy))
    finally:
        _stop_motors_safe(hal)

    failed = [c["name"] for c in checks if c["status"] == "FAIL"]
    passed = [c["name"] for c in checks if c["status"] == "PASS"]
    skipped = [c["name"] for c in checks if c["status"] == "SKIP"]
    ok = len(failed) == 0
    return {
        "ok": ok,
        "passed": passed,
        "failed": failed,
        "skipped": skipped,
        "checks": checks,
        "summary": "PREFLIGHT %s: %d pass, %d fail, %d skip" % (
            "PASS" if ok else "FAIL",
            len(passed),
            len(failed),
            len(skipped),
        ),
    }
