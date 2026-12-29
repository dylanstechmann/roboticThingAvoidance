# Additive REPL boot & bench/mission entrypoint for Pico 2 (RP2350).
# Leaves sealed Nov 6 firmware/pico2/main.py and all legacy modules untouched.
#
# Default behavior on import or boot is strictly IDLE: motors disabled, zero duty.
# Run bring-up, bench, floor, or mission commands only from an interactive REPL
# inside an approved bench/arena setup with the E-stop within reach:
#   >>> import main_v2
#   >>> main_v2.preflight()
#   >>> main_v2.bench("both", run_id=1)
#   >>> main_v2.floor("straight", run_id=1)
#   >>> main_v2.mission(mode="route", run_id=1)
#   >>> main_v2.mission(mode="rl", run_id=2)
#
# Not flashed or validated on physical Pico 2 hardware; synthetic host parity only.
import json

import bench_e02
import config
import field_tables
import floor_e03
from mission_v2 import MissionSessionV2
import preflight_v2
from runner_cal import CalibratedRunner


def _make_hal(hal=None):
    if hal is not None:
        return hal
    from hal import PicoHal
    return PicoHal()


def _join_path(out_dir, filename):
    base = str(out_dir).rstrip("/")
    if not base:
        return "/" + filename
    return base + "/" + filename


def _try_import(mod_name):
    try:
        return __import__(mod_name)
    except Exception:
        return None


def idle(hal=None):
    """Force motors off and return the HAL instance without enabling drive."""
    h = _make_hal(hal)
    if hasattr(h, "set_duty"):
        h.set_duty(0.0, 0.0)
    if hasattr(h, "set_enabled"):
        h.set_enabled(False)
    return h


def load_sim_exports(rl_optional=True):
    """Load simulator-exported config, field tables, and optional RL policy with safe fallbacks."""
    cfg_exp = _try_import("config_sim_export")
    ft_exp = _try_import("field_tables_sim_export")
    rl_exp = _try_import("rl_policy_sim_export")
    rl_policy = getattr(rl_exp, "POLICY", None) if rl_exp is not None else None
    if (not rl_optional) and rl_policy is None:
        raise ImportError("rl_policy_sim_export.POLICY is required when rl_optional=False")
    return {
        "config": cfg_exp if cfg_exp is not None else config,
        "field_tables": ft_exp if ft_exp is not None else field_tables,
        "rl_policy": rl_policy,
        "has_config_export": cfg_exp is not None,
        "has_field_tables_export": ft_exp is not None,
        "has_rl_export": rl_policy is not None,
    }


def preflight(
    routes_dir="/routes",
    include_rl=True,
    hal=None,
    nudge_duty=0.18,
    nudge_s=0.12,
    v_min=9.0,
    v_max=14.5,
):
    """Run E-stop-gated preflight checks across bus, safety latch, nudge, ToF, routes, and RL."""
    h = _make_hal(hal)
    exports = load_sim_exports(rl_optional=True)
    rl_pol = exports["rl_policy"] if include_rl else None
    report = preflight_v2.run_bench_preflight(
        h,
        cfg=exports["config"],
        route_dir=routes_dir,
        rl_policy=rl_pol,
        nudge_duty=nudge_duty,
        nudge_s=nudge_s,
        v_min=v_min,
        v_max=v_max,
    )
    report["exports"] = {
        "has_config_export": exports["has_config_export"],
        "has_field_tables_export": exports["has_field_tables_export"],
        "has_rl_export": exports["has_rl_export"],
    }
    print(report["summary"])
    return report


def bench(motor="both", run_id=1, hal=None, out_dir="/", steps=None, hold_ms=2000, settle_ms=500):
    """Run E02 motor characterization via CalibratedRunner and save telemetry JSONL."""
    h = _make_hal(hal)
    exports = load_sim_exports(rl_optional=True)
    runner = CalibratedRunner(h, mode="BENCH", cfg=exports["config"])
    eff_steps = bench_e02.DEFAULT_STEPS if steps is None else steps
    outcome = bench_e02.run(runner, motor, steps=eff_steps, hold_ms=hold_ms, settle_ms=settle_ms)
    out_path = _join_path(out_dir, "e02-%d.jsonl" % int(run_id))
    lines = bench_e02.save(runner, out_path, json.dumps)
    print("E02 v2 run", run_id, outcome, lines, "records; dropped", runner.log.dropped, "worst late us", runner.worst_late_us)
    return {
        "outcome": outcome,
        "records": lines,
        "dropped": runner.log.dropped,
        "worst_late_ms": runner.worst_late_us // 1000,
        "path": out_path,
        "calibrated": bool(runner.calibration.get("calibrated", False)),
    }


def floor(
    trial="straight",
    direction="left",
    speed_in_s=8.0,
    length_m=1.0,
    yaw_rate_rad_s=2.0,
    revolutions=1.0,
    run_id=1,
    hal=None,
    out_dir="/",
):
    """Run E03 straight or spin floor trial via CalibratedRunner and save telemetry JSONL."""
    h = _make_hal(hal)
    exports = load_sim_exports(rl_optional=True)
    runner = CalibratedRunner(h, mode="DRIVE", cfg=exports["config"])
    built_in = floor_e03.config
    floor_e03.config = exports["config"]  # it has to measure with this robot's wheels, track and encoders
    try:
        if trial == "straight":
            summary = floor_e03.straight(runner, speed_in_s, length_m)
        elif trial == "spin":
            summary = floor_e03.spin(runner, direction, yaw_rate_rad_s, revolutions)
        else:
            raise ValueError("trial must be 'straight' or 'spin'")
    finally:
        floor_e03.config = built_in
    out_path = _join_path(out_dir, "e03-%d.jsonl" % int(run_id))
    lines = floor_e03.save(runner, out_path, json.dumps)
    print("E03 v2 run", run_id, summary, lines, "records; dropped", runner.log.dropped, "worst late us", runner.worst_late_us)
    return {
        "summary": summary,
        "records": lines,
        "dropped": runner.log.dropped,
        "worst_late_ms": runner.worst_late_us // 1000,
        "path": out_path,
        "calibrated": bool(runner.calibration.get("calibrated", False)),
    }


def _save_log(log_obj, path):
    """Write a log to flash after a run; returns (lines, error). A full flash must not lose the report too."""
    try:
        with open(path, "w") as fh:
            return log_obj.dump(lambda line: fh.write(line + "\n"), json.dumps), None
    except OSError as exc:
        return 0, "%s is incomplete: %s" % (path, exc)


def mission(
    mode="route",
    routes_dir="/routes",
    assigned_box=1,
    run_id=1,
    max_steps=0,
    require_preflight=True,
    hal=None,
    out_dir="/",
    start_pose=(8.6, 31.5, 0.0),
    sensor_step_fn=None,
    rl_policy_override=None,
):
    """Run a preflight-gated MissionSessionV2 in 'route' or 'rl' mode and write replay logs.

    sensor_step_fn(step, session) returns what the sensors see. Without it no start signal arrives, so the robot
    stays at the start until the time is up. hal.py has no drivers for those sensors yet.
    """
    if mode not in ("route", "rl"):
        raise ValueError("mode must be 'route' or 'rl'")
    h = _make_hal(hal)
    exports = load_sim_exports(rl_optional=True)
    cfg_mod = exports["config"]
    tables_mod = exports["field_tables"]
    rl_pol = rl_policy_override if rl_policy_override is not None else exports["rl_policy"]

    if mode == "rl" and rl_pol is None:
        idle(h)
        return {
            "ok": False,
            "reason": "missing_rl_policy",
            "mode": mode,
            "state": "STOPPED",
            "steps": 0,
            "preflight": None,
        }

    pf_report = None
    if require_preflight:
        pf_report = preflight_v2.run_bench_preflight(
            h,
            cfg=cfg_mod,
            route_dir=routes_dir,
            rl_policy=rl_pol if mode == "rl" else None,
        )
        if not pf_report["ok"]:
            idle(h)
            return {
                "ok": False,
                "reason": "preflight_failed",
                "mode": mode,
                "state": "STOPPED",
                "steps": 0,
                "preflight": pf_report,
            }

    sess = MissionSessionV2(
        h,
        route_dir=routes_dir,
        start_pose=start_pose,
        cfg=cfg_mod,
        tables=tables_mod,
        default_box=int(assigned_box),
        rl_policy=rl_pol if mode == "rl" else None,
    )
    control_hz = int(getattr(cfg_mod, "CONTROL_HZ", config.CONTROL_HZ))
    auto_stop_ms = int(getattr(cfg_mod, "AUTO_STOP_MS", config.AUTO_STOP_MS))
    step_limit = int(max_steps) if int(max_steps) > 0 else int((auto_stop_ms * control_hz) // 1000)

    steps_run = 0
    last_info = {"state": "WAIT_START", "laps": 0, "pose": start_pose, "duty": (0.0, 0.0)}
    try:
        sess.arm()
        deadline = h.ticks_us() + sess.runner.period_us
        while steps_run < step_limit:
            if sensor_step_fn is not None:
                s_in = sensor_step_fn(steps_run, sess)
            else:
                s_in = {}
            last_info = sess.step_tick(
                gyro_rad_s=float(s_in.get("gyro_rad_s", 0.0)),
                tof_readings=s_in.get("tof_readings"),
                white_readings=s_in.get("white_readings"),
                observations=s_in.get("observations"),
                in_contact=bool(s_in.get("in_contact", False)),
            )
            steps_run += 1
            if sess.supervisor.state in ("DONE", "STOPPED") or sess.runner.safety.stopped:
                break
            deadline = sess.runner.wait_next(deadline)
    finally:
        idle(h)

    telem_path = _join_path(out_dir, "mission-%d-telemetry.jsonl" % int(run_id))
    mlog_path = _join_path(out_dir, "mission-%d-log.jsonl" % int(run_id))
    # The mission log first: it covers the whole run and can be replayed, telemetry holds only the end.
    mlog_lines, mlog_error = _save_log(sess.mission_log, mlog_path)
    telem_lines, telem_error = _save_log(sess.runner.log, telem_path)
    errors = [e for e in (mlog_error, telem_error) if e]
    reason = last_info.get("stop_reason") or ("completed" if last_info["state"] == "DONE" else "step_limit")
    print(
        "Mission v2 run", run_id, last_info["state"], reason, "after", steps_run, "steps;",
        mlog_lines, "mission log lines, dropped", sess.mission_log.dropped, *errors
    )
    return {
        "ok": True,
        "reason": reason,
        "mode": mode,
        "state": last_info["state"],
        "laps": int(last_info["laps"]),
        "steps": steps_run,
        "telemetry_path": telem_path,
        "telemetry_records": telem_lines,
        "telemetry_dropped": sess.runner.log.dropped,
        "mission_log_path": mlog_path,
        "mission_log_records": mlog_lines,
        "mission_log_dropped": sess.mission_log.dropped,
        "log_errors": errors,
        "worst_late_ms": sess.runner.worst_late_us // 1000,
        "preflight": pf_report,
    }


if __name__ == "__main__":
    idle()
