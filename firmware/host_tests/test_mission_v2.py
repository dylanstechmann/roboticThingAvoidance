# Host tests for the additive end-to-end Pico 2 mission runtime (firmware/pico2/mission_v2.py).
# Verifies closed-loop RT10 route execution through CalibratedRunner + EstimatorBoardV2 +
# MissionDriver, asymmetric L/R motor compensation, AUTO_STOP/e-stop/driver-fault safety latches,
# eval_rl_policy_v2 linear & MLP math, telemetry-v1 + mission-log-v1 JSONL schema conformance,
# and MicroPython RP2350 AST lint cleanliness.
import json
import math
import pathlib
import struct
import sys
import tempfile
import unittest

import config
import field_tables
from host_tests.fakes import FakeHal, SimMotor
from mission_v2 import (
    IN_TO_M,
    M_TO_IN,
    MissionLogV2,
    MissionSessionV2,
    MissionSupervisorV2,
    RlPolicyTrackerV2,
    RouteTrackerV2,
    eval_rl_policy_v2,
)
import route_store

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import micropython_lint  # noqa: E402
import telemetry_schema  # noqa: E402


def _write_rt10(path, pts, speed_in_s=10.0, step_in=0.5):
    """Pack a polyline of (x, y) inches into canonical RT10 binary route bytes."""
    dense = [pts[0]]
    for a, b in zip(pts, pts[1:]):
        dx = b[0] - a[0]
        dy = b[1] - a[1]
        d = math.sqrt(dx * dx + dy * dy)
        n = max(1, int(round(d / step_in)))
        for k in range(1, n + 1):
            dense.append((a[0] + dx * k / n, a[1] + dy * k / n))
    count = len(dense)
    xs = [p[0] for p in dense]
    ys = [p[1] for p in dense]
    hs = []
    for i in range(count):
        j = min(count - 1, i + 1)
        i0 = max(0, j - 1)
        hs.append(math.atan2(ys[j] - ys[i0], xs[j] - xs[i0]))
    cs = [0.0] * count
    ss = [float(speed_in_s)] * count
    with open(path, "wb") as f:
        f.write(route_store.MAGIC)
        f.write(struct.pack("<If", count, float(step_in)))
        for col in (xs, ys, hs, cs, ss):
            f.write(struct.pack("<%df" % count, *col))


def _build_synthetic_route_dir(root_dir):
    # Simple closed-loop oval + pit routes inside the 96x48 in organizer field
    _write_rt10(root_dir / "enter.rt", [(8.6, 31.5), (36.5, 31.5), (36.5, 24.0)], speed_in_s=12.0)
    _write_rt10(
        root_dir / "lap.rt",
        [(36.5, 24.0), (44.0, 16.5), (76.0, 16.5), (82.0, 24.0), (76.0, 31.5), (44.0, 31.5), (36.5, 24.0)],
        speed_in_s=12.0,
    )
    for box_id, by in ((1, 7.5), (2, 19.5), (3, 31.5)):
        _write_rt10(root_dir / ("to_pit_%d.rt" % box_id), [(36.5, 24.0), (20.0, 18.0), (8.6, by)], speed_in_s=9.0)
        _write_rt10(root_dir / ("exit_pit_%d.rt" % box_id), [(8.6, by), (20.0, 24.0), (36.5, 24.0)], speed_in_s=9.0)


def _step_200hz_kinematics(hal, sess, obs_fn, max_ticks=32000):
    """Drive FakeHal with true kinematic gyro derived from SimMotor differential wheel velocities."""
    wr = config.WHEEL_RADIUS_M
    ht = config.HALF_TRACK_M
    dt_s = 1.0 / float(config.CONTROL_HZ)
    last_out = None
    for tick in range(max_ticks):
        wl = hal.left.rpm * (2.0 * math.pi / 60.0)
        wr_rad = hal.right.rpm * (2.0 * math.pi / 60.0)
        gyro_true = (wr_rad - wl) * wr / (2.0 * ht)
        last_out = sess.step_tick(
            gyro_rad_s=gyro_true,
            tof_readings=[None] * len(sess.estimator.tof_sensors),
            white_readings=[False] * len(sess.estimator.reflectance_offsets),
            observations=obs_fn(tick, sess),
            in_contact=False,
        )
        hal.t_us += int(round(dt_s * 1e6))
        if last_out["state"] in ("DONE", "STOPPED"):
            break
    return last_out


class MissionV2Tests(unittest.TestCase):
    def test_full_three_lap_exchange_and_park_mission_with_asymmetric_motors(self):
        with tempfile.TemporaryDirectory(prefix="mission_v2_test_") as tmp:
            rdir = pathlib.Path(tmp)
            _build_synthetic_route_dir(rdir)

            hal = FakeHal(step_us=10)
            hal.left = SimMotor(rpm_per_duty=168.0, tau_s=0.04, deadband=0.04)
            hal.right = SimMotor(rpm_per_duty=132.0, tau_s=0.05, deadband=0.07)
            motor_cal = {
                "left": {"k_rpm_per_duty": 168.0, "deadband_duty": 0.04},
                "right": {"k_rpm_per_duty": 132.0, "deadband_duty": 0.07},
            }
            sess = MissionSessionV2(
                hal,
                str(rdir),
                start_pose=(8.6, 31.5, 0.0),
                motor_cal=motor_cal,
                default_box=2,
                has_pickup=True,
                quantize_pwm_16bit=True,
                telemetry_capacity=4000,
                mission_log_capacity=3000,
            )
            sess.supervisor.lap_length_m = 2.0  # matches compact synthetic lap length
            sess.arm()

            out = _step_200hz_kinematics(
                hal,
                sess,
                lambda tick, _s: {"start_signal": tick >= 10, "apriltag_box": 2},
                max_ticks=26000,
            )
            self.assertEqual(out["state"], "DONE", f"Expected DONE, got {out}")
            self.assertEqual(out["laps"], 3)
            self.assertTrue(sess.supervisor.exchange_done)
            self.assertTrue(sess.supervisor.flag_up)
            self.assertIsNone(out["stop_reason"])

            # Verify telemetry-v1.json conformance
            telem_lines = []
            sess.runner.log.dump(telem_lines.append, json.dumps)
            self.assertGreater(len(telem_lines), 100)
            for line in telem_lines[:40]:
                rec = json.loads(line)
                errors = telemetry_schema.validate(rec)
                self.assertEqual(errors, [], f"Telemetry schema errors: {errors}")

            # Verify mission-log-v1.json strict schema conformance (header + records, no extra properties)
            mlog_lines = []
            sess.mission_log.dump(mlog_lines.append, json.dumps)
            self.assertGreater(len(mlog_lines), 50)
            schema = json.loads((ROOT / "schemas" / "mission-log-v1.json").read_text(encoding="utf-8"))
            hdr_req = set(schema["$defs"]["header"]["required"])
            rec_req = set(schema["$defs"]["record"]["required"])
            hdr = json.loads(mlog_lines[0])
            self.assertEqual(set(hdr.keys()), hdr_req)
            self.assertEqual(hdr["v"], 1)
            self.assertEqual(hdr["log"], "mission")
            for raw in mlog_lines[1:40]:
                r = json.loads(raw)
                self.assertEqual(set(r.keys()), rec_req)
                self.assertEqual(r["v"], 1)
                self.assertEqual(len(r["enc"]), 2)
                self.assertEqual(len(r["pose"]), 3)
                for v in r["pose"]:
                    self.assertFalse(math.isnan(v) or math.isinf(v))

    def test_estop_and_driver_fault_latch_immediately_zero_duty(self):
        with tempfile.TemporaryDirectory(prefix="mission_v2_safety_") as tmp:
            rdir = pathlib.Path(tmp)
            _build_synthetic_route_dir(rdir)
            for fault_kind in ("estop", "driver_fault"):
                hal = FakeHal(step_us=10)
                sess = MissionSessionV2(hal, str(rdir), start_pose=(8.6, 31.5, 0.0))
                sess.arm()
                for tick in range(40):
                    if tick == 20:
                        if fault_kind == "estop":
                            hal.estop = True
                        else:
                            hal.fault = True
                    out = sess.step_tick(observations={"start_signal": True})
                    hal.t_us += 5000
                    if tick >= 20:
                        self.assertEqual(out["duty"], (0.0, 0.0))
                self.assertEqual(out["state"], "STOPPED")
                self.assertFalse(hal.enabled)
                self.assertEqual(out["stop_reason"], fault_kind)

    def test_auto_stop_hard_latch_at_178s(self):
        sup = MissionSupervisorV2(auto_stop_s=178.0)
        st0 = sup.update(1.0, {"start_signal": True, "odometry_m": 0.0})
        self.assertEqual(st0["state"], "ENTER")
        st_ok = sup.update(178.9, {"odometry_m": 1.0})
        self.assertEqual(st_ok["state"], "ENTER")
        st_stop = sup.update(179.0, {"odometry_m": 1.0})
        self.assertEqual(st_stop["state"], "STOPPED")
        self.assertEqual(st_stop["stop_reason"], "auto_stop")
        self.assertEqual(st_stop["motion"], "stop")

    def test_eval_rl_policy_v2_linear_and_mlp(self):
        obs = [0.1 * (i - 9) for i in range(18)]
        # Linear: weights[0..17] + bias_v[18] + weights[19..36] + bias_w[37]
        w_lin = [0.0] * 38
        w_lin[6] = 1.5
        w_lin[18] = 0.2
        w_lin[19 + 8] = -2.0
        v, w = eval_rl_policy_v2(w_lin, obs, arch="linear")
        self.assertAlmostEqual(v, math.tanh(1.5 * obs[6] + 0.2), places=9)
        self.assertAlmostEqual(w, math.tanh(-2.0 * obs[8]), places=9)

        # MLP 18->4->2
        h = 4
        w_mlp = [0.05 * ((k % 7) - 3) for k in range(h * 18 + h + 2 * h + 2)]
        vm, wm = eval_rl_policy_v2(w_mlp, obs, arch="mlp", hidden_dim=h)
        self.assertTrue(-1.0 <= vm <= 1.0)
        self.assertTrue(-1.0 <= wm <= 1.0)

    def test_rl_policy_tracker_v2_and_closed_loop_session(self):
        mlp_path = ROOT / "arena_sim" / "project" / "data" / "rl_mlp_sensed_pico2_cem.json"
        mlp_pol = json.loads(mlp_path.read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory(prefix="mission_v2_rl_loop_") as tmp:
            rdir = pathlib.Path(tmp)
            _build_synthetic_route_dir(rdir)
            tbl = route_store.load(str(rdir / "enter.rt"))
            tracker = RlPolicyTrackerV2(tbl, mlp_pol, max_speed_in_s=24.0, max_yaw_rad_s=4.5)
            tracker.update_context(4.0, 0.1, [18.0, 22.0, 14.0, 14.5], "ENTER", 0, 1, False, 1.5, False)
            obs = tracker.build_observation(10.0, 31.5, 0.0)
            self.assertEqual(len(obs), 18)
            for v in obs:
                self.assertFalse(math.isnan(v) or math.isinf(v))
            spd, yaw, done = tracker.command(10.0, 31.5, 0.0)
            self.assertFalse(done)
            self.assertTrue(-24.0 <= spd <= 24.0)
            self.assertTrue(-4.5 <= yaw <= 4.5)

            hal = FakeHal(step_us=10)
            sess = MissionSessionV2(
                hal,
                str(rdir),
                start_pose=(8.6, 31.5, 0.0),
                rl_policy=mlp_pol,
                default_box=1,
            )
            sess.arm()
            non_zero_duty = False
            for tick in range(600):
                wl = hal.left.rpm / 60.0 * math.tau * config.WHEEL_RADIUS_M
                wr = hal.right.rpm / 60.0 * math.tau * config.WHEEL_RADIUS_M
                gyro = (wr - wl) / (2.0 * config.HALF_TRACK_M)
                out = sess.step_tick(
                    gyro_rad_s=gyro,
                    tof_readings=[20.0, 24.0, 14.0, 14.0],
                    observations={"start_signal": True} if tick < 10 else {},
                )
                if abs(out["duty"][0]) > 0.01 or abs(out["duty"][1]) > 0.01:
                    non_zero_duty = True
                hal.t_us += 5000
            self.assertTrue(non_zero_duty, "RL closed-loop session must apply non-zero wheel duty")
            self.assertGreater(sess._odometry_m, 0.15, "RL closed-loop session must drive forward")
            self.assertIn(sess.supervisor.state, ("ENTER", "LAP"))
            t_lines = []
            sess.runner.log.dump(t_lines.append, json.dumps)
            self.assertGreater(len(t_lines), 10)
            self.assertEqual(telemetry_schema.validate_lines(t_lines), [])
            mlog_lines = []
            sess.mission_log.dump(mlog_lines.append, json.dumps)
            self.assertGreater(len(mlog_lines), 10)

    def test_mission_v2_passes_micropython_lint(self):
        problems = micropython_lint.lint(ROOT / "firmware" / "pico2")
        self.assertEqual(problems, [], f"MicroPython lint failed: {problems}")


if __name__ == "__main__":
    unittest.main()
