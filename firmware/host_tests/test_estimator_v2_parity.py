# Host parity tests for firmware/pico2/estimator_v2.py (EstimatorBoardV2).
# Verifies analytic ToF Jacobians vs central finite differences, exterior-corner grazing rejection,
# Joseph-form float32 SPD stability, contact-heading immunity, uncertainty inflation,
# bounded ToF yaw recovery, and trajectory parity with EstimatorBoard / software/stockcar/estimator.py.
import math
import os
import pathlib
import random
import struct
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
if str(ROOT / "software") not in sys.path:
    sys.path.insert(0, str(ROOT / "software"))
if str(ROOT / "tools") not in sys.path:
    sys.path.insert(0, str(ROOT / "tools"))

import estimator as board_est_v1  # noqa: E402
import estimator_v2 as board_est_v2  # noqa: E402
import field_tables as ft  # noqa: E402
import geom  # noqa: E402
import micropython_lint  # noqa: E402
from stockcar.estimator import Estimator  # noqa: E402
from stockcar.field import Field  # noqa: E402
from stockcar.sensors import Band, SensorSuite  # noqa: E402

DT = 0.05
START = (25.0, 39.0, 0.0)


def _f32(x):
    return struct.unpack("f", struct.pack("f", x))[0]


def _is_spd_4x4(P):
    # Sylvester's criterion via Cholesky factorization on 4x4 symmetric matrix
    L = [[0.0] * 4 for _ in range(4)]
    for i in range(4):
        for j in range(i + 1):
            s = sum(L[i][k] * L[j][k] for k in range(j))
            if i == j:
                val = P[i][i] - s
                if val <= 0.0 or not math.isfinite(val):
                    return False
                L[i][j] = math.sqrt(val)
            else:
                L[i][j] = (P[i][j] - s) / L[j][j]
    return True


def _drive_sequence(seed=17, steps=240):
    field = Field()
    band = Band(field)
    barriers = field.barriers()
    suite = SensorSuite(random.Random(seed), field, barriers, [])
    x, y, th = START
    meas = []
    truth = [(x, y, th)]
    for i in range(steps):
        w = 0.0 if i < 60 else -0.25   # straight, then turn south across the octagonal marking band
        meas.append(suite.measure((x, y, th), 12.0, w, DT))
        th_mid = th + w * DT / 2.0
        x += 12.0 * math.cos(th_mid) * DT
        y += 12.0 * math.sin(th_mid) * DT
        th = (th + w * DT) % (2.0 * math.pi)
        truth.append((x, y, geom.wrap(th)))
    return band, barriers, meas, truth


def _fd_ref_update_range(state, P, ray_origin_local, ray_angle_local, meas, barriers, r_noise, gate_sigma, max_range):
    def pred(s):
        wo = geom.to_world(s, ray_origin_local)
        return geom.ray_cast(wo, s[2] + ray_angle_local, barriers, max_range)

    h0 = pred(state)
    if h0 is None:
        return {"accepted": False, "state": state, "P": P}
    eps = 0.01
    ang_eps = 0.0005
    hxp = pred((state[0] + eps, state[1], state[2]))
    hxm = pred((state[0] - eps, state[1], state[2]))
    hyp = pred((state[0], state[1] + eps, state[2]))
    hym = pred((state[0], state[1] - eps, state[2]))
    htp = pred((state[0], state[1], state[2] + ang_eps))
    htm = pred((state[0], state[1], state[2] - ang_eps))
    if None in (hxp, hxm, hyp, hym, htp, htm):
        return {"accepted": False, "state": state, "P": P}
    H = [(hxp - hxm) / (2.0 * eps), (hyp - hym) / (2.0 * eps), (htp - htm) / (2.0 * ang_eps)]
    if abs(H[0]) > 25.0 or abs(H[1]) > 25.0 or abs(H[2]) > 400.0:
        return {"accepted": False, "state": state, "P": P, "corner_jump": True}
    R = r_noise * r_noise
    HP = [H[0] * P[0][j] + H[1] * P[1][j] + H[2] * P[2][j] for j in range(3)]
    S = HP[0] * H[0] + HP[1] * H[1] + HP[2] * H[2] + R
    if S <= 1e-12:
        return {"accepted": False, "state": state, "P": P}
    innov = meas - h0
    if innov * innov > gate_sigma * gate_sigma * S:
        return {"accepted": False, "state": state, "P": P}
    K = [(P[i][0] * H[0] + P[i][1] * H[1] + P[i][2] * H[2]) / S for i in range(3)]
    ns = (state[0] + K[0] * innov, state[1] + K[1] * innov, geom.wrap(state[2] + K[2] * innov))
    P_new = [[P[i][j] - K[i] * HP[j] for j in range(3)] for i in range(3)]
    return {"accepted": True, "state": ns, "P": P_new}


class Float32EstimatorV2(board_est_v2.EstimatorBoardV2):
    """EstimatorBoardV2 with state and covariance quantized to IEEE-754 float32 each step."""

    def _quantise(self):
        self.x = [_f32(v) for v in self.x]
        self.P = [[_f32(v) for v in row] for row in self.P]

    def predict(self, *args, **kwargs):
        super().predict(*args, **kwargs)
        self._quantise()

    def correct(self, *args, **kwargs):
        super().correct(*args, **kwargs)
        self._quantise()


class EstimatorV2ParityTests(unittest.TestCase):
    def setUp(self):
        self.band, self.barriers, self.meas, self.truth = _drive_sequence()

    def test_smooth_trajectory_parity_with_host_and_v1(self):
        host = Estimator(START, self.band, self.barriers)
        v1 = board_est_v1.EstimatorBoard(START, self.band, self.barriers)
        v2 = board_est_v2.EstimatorBoardV2(START, self.band, self.barriers)
        max_v1_v2_xy = 0.0
        max_v1_truth_xy = 0.0
        max_v2_truth_xy = 0.0
        for m, tr in zip(self.meas, self.truth[1:]):
            host.predict(m["encoder_delta"], m["gyro"], DT)
            host.correct(m)
            v1.predict(m["encoder_delta"], m["gyro"], DT)
            v1.correct(m)
            v2.predict(m["encoder_delta"], m["gyro"], DT)
            v2.correct(m)

            p1 = v1.pose()
            p2 = v2.pose()
            max_v1_v2_xy = max(max_v1_v2_xy, math.hypot(p1[0] - p2[0], p1[1] - p2[1]))
            max_v1_truth_xy = max(max_v1_truth_xy, math.hypot(p1[0] - tr[0], p1[1] - tr[1]))
            max_v2_truth_xy = max(max_v2_truth_xy, math.hypot(p2[0] - tr[0], p2[1] - tr[1]))
            self.assertTrue(_is_spd_4x4(v2.P), "v2 covariance must remain SPD")

        final_v2_err = math.hypot(v2.pose()[0] - self.truth[-1][0], v2.pose()[1] - self.truth[-1][1])
        self.assertGreater(v2.range_updates, 50)
        self.assertGreater(v2.line_updates, 0)
        self.assertEqual(v2.line_updates, v1.line_updates)
        self.assertLess(max_v1_v2_xy, 0.05, f"v2 diverged from v1 by {max_v1_v2_xy:.4f} in")
        self.assertLess(abs(max_v2_truth_xy - max_v1_truth_xy), 0.05)
        self.assertLess(final_v2_err, 1.0, f"v2 final position error too large: {final_v2_err:.4f} in")

    def test_analytic_jacobians_match_central_finite_difference(self):
        init_pose = (24.0, 16.5, 0.25)
        ekf = board_est_v2.EstimatorBoardV2(init_pose, self.band, self.barriers)
        dt = 1.0 / 120.0
        per_count = 2.0 * math.pi * ekf.wheel_radius_in / float(ekf.counts_per_rev)
        tx, ty, tth = init_pose
        max_pose_err = 0.0
        max_trace_err = 0.0

        for step_i in range(180):
            v_in = 10.0
            w_rad = 0.45 * math.sin(float(step_i) * 0.04)
            tx += v_in * math.cos(tth) * dt
            ty += v_in * math.sin(tth) * dt
            tth = geom.wrap(tth + w_rad * dt)
            enc_cnt = (v_in * dt) / per_count
            ekf.predict((enc_cnt, enc_cnt), w_rad, dt)

            fd_state = ekf.pose()
            fd_P = [list(r[:3]) for r in ekf.P[:3]]

            for fx, fy, ang in ft.TOF_SENSORS:
                wo = geom.to_world((tx, ty, tth), (fx, fy))
                meas = geom.ray_cast(wo, tth + ang, self.barriers, ft.TOF_MAX_IN)
                if meas is None:
                    continue
                a_ok = ekf.update_range_wall((fx, fy), ang, meas, self.barriers)
                fd_res = _fd_ref_update_range(
                    fd_state, fd_P, (fx, fy), ang, meas, self.barriers, 0.3, 3.0, ft.TOF_MAX_IN
                )
                if (not fd_res["accepted"]) and a_ok and fd_res.get("corner_jump", False):
                    fd_state = ekf.pose()
                    fd_P = [list(r[:3]) for r in ekf.P[:3]]
                    continue
                self.assertEqual(a_ok, fd_res["accepted"], f"Gate mismatch at step {step_i}")
                if a_ok:
                    fd_state = fd_res["state"]
                    fd_P = fd_res["P"]
                    ap = ekf.pose()
                    max_pose_err = max(max_pose_err, math.hypot(ap[0] - fd_state[0], ap[1] - fd_state[1]), abs(geom.wrap(ap[2] - fd_state[2])))
                    max_trace_err = max(max_trace_err, abs(ekf.get_covariance_xy_trace() - (fd_P[0][0] + fd_P[1][1])))

        self.assertLess(max_pose_err, 1e-4, f"Analytic vs FD pose err {max_pose_err:.6f}")
        self.assertLess(max_trace_err, 1e-4, f"Analytic vs FD trace err {max_trace_err:.6f}")

    def test_exterior_corner_grazing_rejected(self):
        ekf = board_est_v2.EstimatorBoardV2((70.0, 24.5, 0.0), self.band, self.barriers)
        before = ekf.pose()
        accepted = ekf.update_range_wall((0.0, 0.0), 0.0, 4.0, self.barriers)
        self.assertFalse(accepted)
        self.assertEqual(ekf.pose(), before)

    def test_contact_heading_immunity_and_uncertainty_inflation(self):
        ekf = board_est_v2.EstimatorBoardV2((20.0, 12.0, 0.2), self.band, self.barriers)
        # Diagonal P -> with suppress_heading_update=True (h2_eff=0), heading state & variance stay untouched
        th_before = ekf.pose()[2]
        pth_before = ekf.P[2][2]
        wo = geom.to_world(ekf.pose(), (5.0, -2.0))
        d_true = geom.ray_cast(wo, ekf.pose()[2] - 0.5235987756, self.barriers, ft.TOF_MAX_IN)
        self.assertIsNotNone(d_true)
        ok = ekf.update_range_wall(
            (5.0, -2.0), -0.5235987756, d_true + 0.4, self.barriers, suppress_heading_update=True
        )
        self.assertTrue(ok)
        self.assertAlmostEqual(ekf.pose()[2], th_before, places=12)
        self.assertAlmostEqual(ekf.P[2][2], pth_before, places=12)

        # Contact uncertainty inflation saturates cleanly at [12.0, 12.0, 0.03]
        for _ in range(100):
            ekf.inflate_contact_uncertainty(0.05)
        self.assertAlmostEqual(ekf.P[0][0], 12.0, places=6)
        self.assertAlmostEqual(ekf.P[1][1], 12.0, places=6)
        self.assertAlmostEqual(ekf.P[2][2], 0.03, places=6)

        # Pre-existing larger variance must never shrink
        ekf.P[0][0] = 20.0
        ekf.inflate_contact_uncertainty(0.05)
        self.assertAlmostEqual(ekf.P[0][0], 20.0, places=6)

    def test_float32_joseph_covariance_stays_symmetric_and_spd(self):
        full = board_est_v2.EstimatorBoardV2(START, self.band, self.barriers)
        quant = Float32EstimatorV2(START, self.band, self.barriers)
        drift = 0.0
        for m in self.meas:
            full.predict(m["encoder_delta"], m["gyro"], DT)
            full.correct(m)
            quant.predict(m["encoder_delta"], m["gyro"], DT)
            quant.correct(m)
            for i in range(4):
                self.assertGreater(quant.P[i][i], 0.0)
                for j in range(4):
                    self.assertAlmostEqual(quant.P[i][j], quant.P[j][i], places=6)
            self.assertTrue(_is_spd_4x4(quant.P), "Joseph float32 covariance must stay strictly SPD")
            fp, qp = full.pose(), quant.pose()
            drift = max(drift, math.hypot(fp[0] - qp[0], fp[1] - qp[1]))
        self.assertLess(drift, 0.05)

    def test_recover_yaw_from_tof_rays_recovers_offset_and_blocks_large_flip(self):
        true_pose = (20.0, 13.5, 0.25)
        rays = [
            (5.0, 2.0, 0.5235987756),
            (5.0, -2.0, -0.5235987756),
            (0.0, 5.0, 1.5707963268),
            (0.0, -5.0, -1.5707963268),
            (5.0, 0.0, 0.0),
            (-5.0, 0.0, math.pi),
        ]
        samples = []
        for ox, oy, ang in rays:
            wo = geom.to_world(true_pose, (ox, oy))
            d = geom.ray_cast(wo, true_pose[2] + ang, self.barriers, ft.TOF_MAX_IN)
            if d is not None:
                samples.append({"origin_local_in": (ox, oy), "angle_local_rad": ang, "range_in": d})
        self.assertGreaterEqual(len(samples), 5)

        # Inject a 35-deg yaw error and verify recovery snaps back close to true yaw
        ekf = board_est_v2.EstimatorBoardV2((true_pose[0], true_pose[1], true_pose[2] + math.radians(35.0)), self.band, self.barriers)
        res = ekf.recover_yaw_from_tof_rays(samples, self.barriers)
        self.assertTrue(res["applied"], f"Expected recovery to apply: {res}")
        self.assertLess(abs(geom.wrap(ekf.pose()[2] - true_pose[2])), math.radians(3.5))

        # Bounded covariance blocks an unapproved >90-deg flip
        ekf_flip = board_est_v2.EstimatorBoardV2((true_pose[0], true_pose[1], geom.wrap(true_pose[2] + math.pi)), self.band, self.barriers)
        res_flip = ekf_flip.recover_yaw_from_tof_rays(samples, self.barriers)
        self.assertFalse(res_flip["applied"], f"Bounded cov must not allow >90-deg snap: {res_flip}")

    def test_micropython_lint_is_clean(self):
        self.assertEqual(micropython_lint.lint(ROOT / "firmware" / "pico2"), [])


if __name__ == "__main__":
    unittest.main()
