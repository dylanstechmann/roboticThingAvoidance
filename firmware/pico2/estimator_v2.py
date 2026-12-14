# Additive on-board EKF v2 for Pico 2 (RP2350) MicroPython & CPython host parity.
#
# Ports arena_sim/project/sim_core/ekf_estimator.gd without mutating sealed firmware/pico2/estimator.py:
# - Analytic ToF wall-range Jacobians with exterior-corner grazing rejection & optional FOV cone.
# - Unrolled Joseph-form stabilized 4x4 covariance update + in-place symmetrization (float32 SPD safe).
# - Contact-heading immunity (suppress_heading_update) and contact uncertainty inflation.
# - Covariance-scaled line crossing ("ring" and "nearest") and bounded ToF yaw recovery.
# - Accepts either firmware/pico2/field_tables.py or exported field_tables_sim_export.py.
#
# Not flashed or validated on physical hardware; synthetic host/simulator parity only.
import math

import field_tables as ft
import geom

TWO_PI = 2.0 * math.pi
DEG_TO_RAD = math.pi / 180.0
RAD_TO_DEG = 180.0 / math.pi

DEFAULT_WHEEL_RADIUS_IN = 40.0 / 25.4
DEFAULT_COUNTS_PER_REV = 1120
GYRO_NOISE_RAD_S = 0.02
LINE_NOISE_IN = 0.1
SHALLOWEST_CROSSING = 0.15
TOF_RANGE_NOISE_IN = 0.3
TOF_GATE_SIGMA = 3.0
STILLNESS_GATE_SIGMA = 4.0


def _is_finite(v):
    return not math.isnan(v) and not math.isinf(v)


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def _recovery_prior_penalty(dth_abs, dxy_len, unbounded_cov):
    xy_pen = (0.10 if unbounded_cov else 0.22) * dxy_len
    if unbounded_cov:
        return 0.08 * dth_abs + xy_pen
    half_pi = 0.5 * math.pi
    flip_pen = (1.20 * (dth_abs - half_pi) / half_pi) if dth_abs > half_pi else 0.0
    return 0.18 * dth_abs + flip_pen + xy_pen


def _yaw_sector_bin(yaw_rad):
    norm = (yaw_rad + math.pi) % TWO_PI
    if norm < 0.0:
        norm += TWO_PI
    idx = int(math.floor(norm / (TWO_PI / 12.0)))
    if idx < 0:
        return 0
    if idx > 11:
        return 11
    return idx


class BandV2:
    """White octagonal marking band sourced from field_tables or field_tables_sim_export."""

    def __init__(self, tables=None):
        src = ft if tables is None else tables
        self.outer = [tuple(p) for p in src.BAND_OUTER]
        self.inner = [tuple(p) for p in src.BAND_INNER]


def _extract_axis_aligned_rect(poly):
    if len(poly) != 4:
        return None
    xs = [float(p[0]) for p in poly]
    ys = [float(p[1]) for p in poly]
    x0 = min(xs)
    x1 = max(xs)
    y0 = min(ys)
    y1 = max(ys)
    if x1 - x0 <= 1e-9 or y1 - y0 <= 1e-9:
        return None
    for px, py in zip(xs, ys):
        on_x = abs(px - x0) <= 1e-6 or abs(px - x1) <= 1e-6
        on_y = abs(py - y0) <= 1e-6 or abs(py - y1) <= 1e-6
        if not (on_x and on_y):
            return None
    # Confirm all four edges are axis-aligned
    for i in range(4):
        j = (i + 1) % 4
        dx = abs(xs[j] - xs[i])
        dy = abs(ys[j] - ys[i])
        if dx > 1e-6 and dy > 1e-6:
            return None
    return (x0, y0, x1, y1)


class EstimatorBoardV2:
    """Analytic, Joseph-form, contact-heading-immune 4-state EKF matching EkfEstimator.gd."""

    def __init__(
        self,
        pose,
        band=None,
        barriers=None,
        pos_sd=0.5,
        heading_sd=0.03,
        bias_sd=0.02,
        tables=None,
    ):
        self.tables = ft if tables is None else tables
        self.wheel_radius_in = float(getattr(self.tables, "WHEEL_RADIUS_IN", DEFAULT_WHEEL_RADIUS_IN))
        self.counts_per_rev = int(getattr(self.tables, "COUNTS_PER_REV", DEFAULT_COUNTS_PER_REV))
        self.tof_max_in = float(getattr(self.tables, "TOF_MAX_IN", 40.0))
        self.gyro_noise_rad_s = float(getattr(self.tables, "GYRO_NOISE_RAD_S", GYRO_NOISE_RAD_S))
        self.line_noise_in = float(getattr(self.tables, "LINE_NOISE_IN", LINE_NOISE_IN))
        self.shallowest_crossing = float(getattr(self.tables, "SHALLOWEST_CROSSING", SHALLOWEST_CROSSING))
        self.reflectance_offsets = [tuple(p) for p in getattr(self.tables, "REFLECTANCE_OFFSETS", ft.REFLECTANCE_OFFSETS)]
        self.tof_sensors = [tuple(s) for s in getattr(self.tables, "TOF_SENSORS", ft.TOF_SENSORS)]

        self.band = band if band is not None else BandV2(self.tables)
        self.barriers = barriers if barriers is not None else getattr(self.tables, "BARRIERS", ft.BARRIERS)
        self.matching = "ring"
        self.use_stillness = True

        self.x = [0.0, 0.0, 0.0, 0.0]
        self.P = geom.mat(4, 4)
        self._aabbs = []
        self._segs = []
        self._cached_barriers_ref = None
        self._cached_barriers_len = -1

        self.before = (0.0, 0.0, 0.0)
        self.after = (0.0, 0.0, 0.0)
        self.line_updates = 0
        self.line_skipped = 0
        self.bias_updates = 0
        self.range_updates = 0
        self.range_rejected = 0

        self.init_pose(pose, pos_sd=pos_sd, heading_sd=heading_sd, bias_sd=bias_sd)
        self._ensure_barrier_cache(self.barriers)

    def configure_wheel(self, wheel_radius_in, counts_per_rev):
        if _is_finite(wheel_radius_in) and wheel_radius_in > 0.0:
            self.wheel_radius_in = float(wheel_radius_in)
        if int(counts_per_rev) > 0:
            self.counts_per_rev = int(counts_per_rev)

    def init_pose(self, pose, pos_sd=0.5, heading_sd=0.03, bias_sd=0.02):
        px = float(pose[0]) if _is_finite(pose[0]) else 0.0
        py = float(pose[1]) if _is_finite(pose[1]) else 0.0
        pth = geom.wrap(float(pose[2])) if _is_finite(pose[2]) else 0.0
        self.x = [px, py, pth, 0.0]
        self.P = [
            [pos_sd * pos_sd, 0.0, 0.0, 0.0],
            [0.0, pos_sd * pos_sd, 0.0, 0.0],
            [0.0, 0.0, heading_sd * heading_sd, 0.0],
            [0.0, 0.0, 0.0, bias_sd * bias_sd],
        ]
        self.before = (px, py, pth)
        self.after = (px, py, pth)
        self.line_updates = 0
        self.line_skipped = 0
        self.bias_updates = 0
        self.range_updates = 0
        self.range_rejected = 0

    def pose(self):
        return self.x[0], self.x[1], self.x[2]

    def get_gyro_bias_rad_s(self):
        return self.x[3]

    def get_covariance_xy_trace(self):
        tr = self.P[0][0] + self.P[1][1]
        return tr if _is_finite(tr) else 0.0

    def predict(self, encoder_delta, gyro, dt):
        if not _is_finite(dt) or dt <= 0.0:
            return
        d0 = float(encoder_delta[0])
        d1 = float(encoder_delta[1])
        g = float(gyro)
        if not (_is_finite(d0) and _is_finite(d1) and _is_finite(g)):
            return

        cpr = self.counts_per_rev if self.counts_per_rev > 0 else 1
        per_count = TWO_PI * self.wheel_radius_in / float(cpr)
        ds = 0.5 * (d0 + d1) * per_count
        px, py, pth, pb = self.x[0], self.x[1], self.x[2], self.x[3]
        dth = (g - pb) * dt
        mid = pth + 0.5 * dth
        sin_mid = math.sin(mid)
        cos_mid = math.cos(mid)

        nx = px + ds * cos_mid
        ny = py + ds * sin_mid
        nth = geom.wrap(pth + dth)

        self.before = (px, py, pth)
        self.x[0] = nx
        self.x[1] = ny
        self.x[2] = nth
        self.after = (nx, ny, nth)

        f02 = -ds * sin_mid
        f03 = 0.5 * ds * sin_mid * dt
        f12 = ds * cos_mid
        f13 = -0.5 * ds * cos_mid * dt
        f23 = -dt

        qs_base = 0.02 * abs(ds) + per_count
        q_s = qs_base * qs_base
        qth_a = 0.02 * dt
        qth_b = 0.002 * abs(dth)
        q_th = qth_a * qth_a + qth_b * qth_b
        q_b = 1e-8

        r0, r1, r2, r3 = self.P[0], self.P[1], self.P[2], self.P[3]
        p00, p01, p02, p03 = r0[0], r0[1], r0[2], r0[3]
        p10, p11, p12, p13 = r1[0], r1[1], r1[2], r1[3]
        p20, p21, p22, p23 = r2[0], r2[1], r2[2], r2[3]
        p30, p31, p32, p33 = r3[0], r3[1], r3[2], r3[3]

        fp00 = p00 + f02 * p20 + f03 * p30
        fp01 = p01 + f02 * p21 + f03 * p31
        fp02 = p02 + f02 * p22 + f03 * p32
        fp03 = p03 + f02 * p23 + f03 * p33

        fp10 = p10 + f12 * p20 + f13 * p30
        fp11 = p11 + f12 * p21 + f13 * p31
        fp12 = p12 + f12 * p22 + f13 * p32
        fp13 = p13 + f12 * p23 + f13 * p33

        fp20 = p20 + f23 * p30
        fp21 = p21 + f23 * p31
        fp22 = p22 + f23 * p32
        fp23 = p23 + f23 * p33

        q00 = fp00 + fp02 * f02 + fp03 * f03 + q_s
        q01 = fp01 + fp02 * f12 + fp03 * f13
        q02 = fp02 + fp03 * f23
        q03 = fp03

        q10 = fp10 + fp12 * f02 + fp13 * f03
        q11 = fp11 + fp12 * f12 + fp13 * f13 + q_s
        q12 = fp12 + fp13 * f23
        q13 = fp13

        q20 = fp20 + fp22 * f02 + fp23 * f03
        q21 = fp21 + fp22 * f12 + fp23 * f13
        q22 = fp22 + fp23 * f23 + q_th
        q23 = fp23

        q30 = p30 + p32 * f02 + p33 * f03
        q31 = p31 + p32 * f12 + p33 * f13
        q32 = p32 + p33 * f23
        q33 = p33 + q_b

        s01 = 0.5 * (q01 + q10)
        s02 = 0.5 * (q02 + q20)
        s03 = 0.5 * (q03 + q30)
        s12 = 0.5 * (q12 + q21)
        s13 = 0.5 * (q13 + q31)
        s23 = 0.5 * (q23 + q32)
        r0[0], r0[1], r0[2], r0[3] = q00, s01, s02, s03
        r1[0], r1[1], r1[2], r1[3] = s01, q11, s12, s13
        r2[0], r2[1], r2[2], r2[3] = s02, s12, q22, s23
        r3[0], r3[1], r3[2], r3[3] = s03, s13, s23, q33

    def inflate_contact_uncertainty(self, dt):
        if not _is_finite(dt) or dt <= 0.0:
            return
        p0 = self.P[0][0]
        p1 = self.P[1][1]
        p2 = self.P[2][2]
        d0 = max(0.0, min(12.0, p0 + 6.0 * dt) - p0)
        d1 = max(0.0, min(12.0, p1 + 6.0 * dt) - p1)
        d2 = max(0.0, min(0.03, p2 + 0.02 * dt) - p2)
        self.P[0][0] = p0 + d0
        self.P[1][1] = p1 + d1
        self.P[2][2] = p2 + d2

    def update_stillness(self, gyro_rad_s, gyro_noise_rad_s=None, gate_sigma=STILLNESS_GATE_SIGMA):
        noise = self.gyro_noise_rad_s if gyro_noise_rad_s is None else float(gyro_noise_rad_s)
        if not self.use_stillness or not _is_finite(gyro_rad_s) or not _is_finite(noise) or noise <= 0.0:
            return False
        innov = float(gyro_rad_s) - self.x[3]
        ok = self._scalar_update_4(0.0, 0.0, 0.0, 1.0, innov, noise * noise, float(gate_sigma))
        if ok:
            self.bias_updates += 1
        return ok

    def _append_poly_segments(self, pts, barrier_idx):
        n = len(pts)
        if n < 2:
            return
        for i in range(n):
            ax, ay = float(pts[i][0]), float(pts[i][1])
            bx, by = float(pts[(i + 1) % n][0]), float(pts[(i + 1) % n][1])
            ex = bx - ax
            ey = by - ay
            elen = geom.hypot2(ex, ey)
            if elen <= 1e-12:
                continue
            self._segs.append((ax, ay, bx, by, ey / elen, -ex / elen, barrier_idx))

    def _ensure_barrier_cache(self, barriers):
        if barriers is None or len(barriers) == 0:
            self._aabbs = []
            self._segs = []
            self._cached_barriers_ref = None
            self._cached_barriers_len = 0
            return False
        if barriers is self._cached_barriers_ref and len(barriers) == self._cached_barriers_len:
            return len(self._aabbs) > 0 or len(self._segs) > 0

        self._aabbs = []
        self._segs = []
        self._cached_barriers_ref = barriers
        self._cached_barriers_len = len(barriers)
        for idx, b in enumerate(barriers):
            if isinstance(b, dict):
                x0 = float(b.get("x0", 0.0))
                y0 = float(b.get("y0", 0.0))
                x1 = float(b.get("x1", 0.0))
                y1 = float(b.get("y1", 0.0))
                dyaw = float(b.get("dyaw_rad", 0.0))
                ax0 = x0 if x0 <= x1 else x1
                ax1 = x1 if x0 <= x1 else x0
                ay0 = y0 if y0 <= y1 else y1
                ay1 = y1 if y0 <= y1 else y0
                if abs(dyaw) < 1e-12:
                    self._aabbs.append((ax0, ay0, ax1, ay1, idx))
                else:
                    cx = 0.5 * (ax0 + ax1)
                    cy = 0.5 * (ay0 + ay1)
                    hl = 0.5 * (ax1 - ax0)
                    hw = 0.5 * (ay1 - ay0)
                    c = math.cos(dyaw)
                    s = math.sin(dyaw)
                    corners = (
                        (cx + c * hl - s * hw, cy + s * hl + c * hw),
                        (cx - c * hl - s * hw, cy - s * hl + c * hw),
                        (cx - c * hl + s * hw, cy - s * hl - c * hw),
                        (cx + c * hl + s * hw, cy + s * hl - c * hw),
                    )
                    self._append_poly_segments(corners, idx)
            else:
                rect = _extract_axis_aligned_rect(b)
                if rect is not None:
                    self._aabbs.append((rect[0], rect[1], rect[2], rect[3], idx))
                else:
                    self._append_poly_segments(b, idx)
        return len(self._aabbs) > 0 or len(self._segs) > 0

    def _point_covered_by_other_aabb_xy(self, px, py, exclude_idx):
        for ax0, ay0, ax1, ay1, bidx in self._aabbs:
            if bidx == exclude_idx:
                continue
            if px >= ax0 - 1e-4 and px <= ax1 + 1e-4 and py >= ay0 - 1e-4 and py <= ay1 + 1e-4:
                return True
        return False

    def _ray_cast_barriers_fast(self, ox, oy, angle_rad, barriers, max_range_in):
        if not (_is_finite(ox) and _is_finite(oy) and _is_finite(angle_rad)):
            return None
        if not self._ensure_barrier_cache(barriers):
            return None

        ux = math.cos(angle_rad)
        uy = math.sin(angle_rad)
        inf = float("inf")
        best_t = inf
        best_ax = 0.0
        best_ay = 0.0
        best_bx = 0.0
        best_by = 0.0
        best_nx = 0.0
        best_ny = 0.0
        best_idx = -1
        ux_small = abs(ux) < 1e-12
        uy_small = abs(uy) < 1e-12
        inv_x = 0.0 if ux_small else (1.0 / ux)
        inv_y = 0.0 if uy_small else (1.0 / uy)

        for ax0, ay0, ax1, ay1, bidx in self._aabbs:
            tx_min = -inf
            tx_max = inf
            nx_enter = 0.0
            nx_exit = 0.0
            if ux_small:
                if ox < ax0 or ox > ax1:
                    continue
            else:
                t1 = (ax0 - ox) * inv_x
                t2 = (ax1 - ox) * inv_x
                if t1 <= t2:
                    tx_min = t1
                    tx_max = t2
                    nx_enter = -1.0
                    nx_exit = 1.0
                else:
                    tx_min = t2
                    tx_max = t1
                    nx_enter = 1.0
                    nx_exit = -1.0

            ty_min = -inf
            ty_max = inf
            ny_enter = 0.0
            ny_exit = 0.0
            if uy_small:
                if oy < ay0 or oy > ay1:
                    continue
            else:
                t1y = (ay0 - oy) * inv_y
                t2y = (ay1 - oy) * inv_y
                if t1y <= t2y:
                    ty_min = t1y
                    ty_max = t2y
                    ny_enter = -1.0
                    ny_exit = 1.0
                else:
                    ty_min = t2y
                    ty_max = t1y
                    ny_enter = 1.0
                    ny_exit = -1.0

            t_enter = tx_min if tx_min > ty_min else ty_min
            t_exit = tx_max if tx_max < ty_max else ty_max
            if t_exit < 0.0 or t_enter > t_exit:
                continue

            t_hit = t_enter if t_enter >= 0.0 else t_exit
            if t_hit < 0.0 or t_hit > max_range_in or t_hit >= best_t:
                continue

            best_t = t_hit
            best_idx = bidx
            if t_enter >= 0.0:
                if tx_min >= ty_min:
                    xf = ax0 if nx_enter < 0.0 else ax1
                    best_ax, best_ay, best_bx, best_by = xf, ay0, xf, ay1
                    best_nx, best_ny = nx_enter, 0.0
                else:
                    yf = ay0 if ny_enter < 0.0 else ay1
                    best_ax, best_ay, best_bx, best_by = ax0, yf, ax1, yf
                    best_nx, best_ny = 0.0, ny_enter
            else:
                if tx_max <= ty_max:
                    xf_ex = ax1 if nx_exit > 0.0 else ax0
                    best_ax, best_ay, best_bx, best_by = xf_ex, ay0, xf_ex, ay1
                    best_nx, best_ny = -nx_exit, 0.0
                else:
                    yf_ex = ay1 if ny_exit > 0.0 else ay0
                    best_ax, best_ay, best_bx, best_by = ax0, yf_ex, ax1, yf_ex
                    best_nx, best_ny = 0.0, -ny_exit

        for ax, ay, bx, by, snx, sny, sidx in self._segs:
            ex = bx - ax
            ey = by - ay
            den = ux * ey - uy * ex
            if abs(den) < 1e-12:
                continue
            inv_den = 1.0 / den
            dx0 = ax - ox
            dy0 = ay - oy
            t = (dx0 * ey - dy0 * ex) * inv_den
            if t < 0.0 or t > max_range_in or t >= best_t:
                continue
            u_seg = (dx0 * uy - dy0 * ux) * inv_den
            if 0.0 <= u_seg <= 1.0:
                if snx * ux + sny * uy > 0.0:
                    snx = -snx
                    sny = -sny
                best_t = t
                best_ax, best_ay, best_bx, best_by = ax, ay, bx, by
                best_nx, best_ny = snx, sny
                best_idx = sidx

        if math.isinf(best_t):
            return None
        return (best_t, best_ax, best_ay, best_bx, best_by, best_nx, best_ny, best_idx)

    def update_range_wall(
        self,
        ray_origin_local,
        ray_angle_local,
        measured_in,
        barriers=None,
        range_noise_in=TOF_RANGE_NOISE_IN,
        gate_sigma=TOF_GATE_SIGMA,
        max_range_in=None,
        fov_cone_deg=0.0,
        subray_count=1,
        max_h2_jac=400.0,
        suppress_heading_update=False,
    ):
        if measured_in is None:
            self.range_rejected += 1
            return False
        meas = float(measured_in)
        r_ang_local = float(ray_angle_local)
        ox_l = float(ray_origin_local[0])
        oy_l = float(ray_origin_local[1])
        r_noise = float(range_noise_in)
        if (
            not _is_finite(meas)
            or meas < 0.0
            or not _is_finite(r_ang_local)
            or not _is_finite(ox_l)
            or not _is_finite(oy_l)
            or not _is_finite(r_noise)
            or r_noise <= 0.0
        ):
            self.range_rejected += 1
            return False

        use_barriers = self.barriers if barriers is None else barriers
        eff_max_range = self.tof_max_in if max_range_in is None else float(max_range_in)

        th = self.x[2]
        c = math.cos(th)
        s = math.sin(th)
        px_ray = self.x[0] + ox_l * c - oy_l * s
        py_ray = self.x[1] + ox_l * s + oy_l * c
        ray_ang = th + r_ang_local
        eff_noise = r_noise
        best_hit = None

        if _is_finite(fov_cone_deg) and fov_cone_deg > 0.0 and subray_count > 1:
            half_cone = 0.5 * fov_cone_deg * DEG_TO_RAD
            best_ang = ray_ang
            for si in range(subray_count):
                frac = -1.0 + 2.0 * float(si) / float(subray_count - 1)
                sa = ray_ang + frac * half_cone
                hit = self._ray_cast_barriers_fast(px_ray, py_ray, sa, use_barriers, eff_max_range)
                if hit is not None and (best_hit is None or hit[0] < best_hit[0]):
                    best_hit = hit
                    best_ang = sa
            ray_ang = best_ang
            eff_noise = math.sqrt(r_noise * r_noise + 0.35 * 0.35)
        else:
            best_hit = self._ray_cast_barriers_fast(px_ray, py_ray, ray_ang, use_barriers, eff_max_range)

        if best_hit is None:
            self.range_rejected += 1
            return False

        h0, sax, say, sbx, sby, nx, ny, hit_bi = best_hit
        ux = math.cos(ray_ang)
        uy = math.sin(ray_ang)
        denom = nx * ux + ny * uy
        if abs(denom) < 1e-9 or denom >= 0.0:
            self.range_rejected += 1
            return False

        # Reject exterior-corner grazing discontinuities matching ekf_estimator.gd:354-362
        phx = px_ray + h0 * ux
        phy = py_ray + h0 * uy
        da = geom.hypot2(phx - sax, phy - say)
        db = geom.hypot2(phx - sbx, phy - sby)
        if (da if da < db else db) <= 0.011:
            if not self._point_covered_by_other_aabb_xy(phx, phy, hit_bi):
                self.range_rejected += 1
                return False

        p_perp_x = -oy_l * c - ox_l * s
        p_perp_y = -oy_l * s + ox_l * c
        h0_jac = -nx / denom
        h1_jac = -ny / denom
        h2_jac = (-(nx * p_perp_x + ny * p_perp_y) - h0 * (nx * (-uy) + ny * ux)) / denom

        eff_max_h2 = 400.0 if max_h2_jac <= 0.0 else _clamp(float(max_h2_jac), 0.05, 400.0)
        if abs(h0_jac) > 25.0 or abs(h1_jac) > 25.0 or abs(h2_jac) > eff_max_h2:
            self.range_rejected += 1
            return False

        h2_eff = 0.0 if suppress_heading_update else h2_jac
        ok = self._scalar_update_4(h0_jac, h1_jac, h2_eff, 0.0, meas - h0, eff_noise * eff_noise, float(gate_sigma))
        if ok:
            self.range_updates += 1
        else:
            self.range_rejected += 1
        return ok

    def update_line_crossing(
        self,
        sensor_offset_local,
        turned_white,
        outer_ring=None,
        inner_ring=None,
        noise_scale=1.0,
        suppress_heading_update=False,
    ):
        o_ring = self.band.outer if outer_ring is None else outer_ring
        i_ring = self.band.inner if inner_ring is None else inner_ring
        if len(o_ring) < 3 or len(i_ring) < 3:
            return False

        sx, sy, sth = self.x[0], self.x[1], self.x[2]
        eff_nscale = max(1.0, float(noise_scale)) if _is_finite(noise_scale) else 1.0
        xy_trace = self.get_covariance_xy_trace()
        cov_scale = 1.0 + max(0.0, xy_trace - 2.5) * 1.5
        damp_head = bool(suppress_heading_update) or (xy_trace > 2.5 and eff_nscale > 1.2)
        off = (float(sensor_offset_local[0]), float(sensor_offset_local[1]))

        if self.matching == "nearest":
            pt0 = geom.to_world((sx, sy, sth), off)
            h0 = min(geom.ring_distance(pt0, o_ring), geom.ring_distance(pt0, i_ring))
            if not _is_finite(h0):
                return False
            ptx = geom.to_world((sx + 0.01, sy, sth), off)
            pty = geom.to_world((sx, sy + 0.01, sth), off)
            ptt = geom.to_world((sx, sy, sth + 0.001), off)
            hx = min(geom.ring_distance(ptx, o_ring), geom.ring_distance(ptx, i_ring))
            hy = min(geom.ring_distance(pty, o_ring), geom.ring_distance(pty, i_ring))
            ht = min(geom.ring_distance(ptt, o_ring), geom.ring_distance(ptt, i_ring))
            if not (_is_finite(hx) and _is_finite(hy) and _is_finite(ht)):
                return False
            r_near = (0.15 * eff_nscale) * (0.15 * eff_nscale) * cov_scale
            h2_n = 0.0 if damp_head else (ht - h0) * 1000.0
            ok_near = self._scalar_update_4((hx - h0) * 100.0, (hy - h0) * 100.0, h2_n, 0.0, -h0, r_near, 3.0)
            if ok_near:
                self.line_updates += 1
            return ok_near

        start = geom.to_world(self.before, off)
        end = geom.to_world(self.after, off)
        mx = end[0] - start[0]
        my = end[1] - start[1]
        length = geom.hypot2(mx, my)
        if length < 1e-6:
            self.line_skipped += 1
            return False
        onx, ony = geom.outward_normal(end, o_ring)
        along = (mx * onx + my * ony) / length
        if abs(along) < self.shallowest_crossing:
            self.line_skipped += 1
            return False

        ring = i_ring if ((along > 0.0) == bool(turned_white)) else o_ring
        bx = -0.5 * mx
        by = -0.5 * my
        eff_line_sigma = self.line_noise_in * eff_nscale
        r_var = (eff_line_sigma * eff_line_sigma + (length * length) / 12.0) * cov_scale

        rp0 = geom.to_world((sx, sy, sth), off)
        rh0 = geom.ring_distance((rp0[0] + bx, rp0[1] + by), ring)
        if not _is_finite(rh0):
            return False
        rpx = geom.to_world((sx + 0.01, sy, sth), off)
        rpy = geom.to_world((sx, sy + 0.01, sth), off)
        rpt = geom.to_world((sx, sy, sth + 0.001), off)
        rhx = geom.ring_distance((rpx[0] + bx, rpx[1] + by), ring)
        rhy = geom.ring_distance((rpy[0] + bx, rpy[1] + by), ring)
        rht = geom.ring_distance((rpt[0] + bx, rpt[1] + by), ring)
        if not (_is_finite(rhx) and _is_finite(rhy) and _is_finite(rht)):
            return False

        h2_ring = 0.0 if damp_head else (rht - rh0) * 1000.0
        ok = self._scalar_update_4((rhx - rh0) * 100.0, (rhy - rh0) * 100.0, h2_ring, 0.0, -rh0, r_var, 3.0)
        if ok:
            self.line_updates += 1
        return ok

    def correct(
        self,
        meas,
        use_lines=True,
        use_ranges=True,
        suppress_heading_update=False,
        line_noise_scale=1.0,
        fov_cone_deg=0.0,
        subray_count=1,
        max_h2_jac=400.0,
    ):
        if self.use_stillness and tuple(meas.get("encoder_delta", (1, 1))) == (0, 0):
            self.update_stillness(meas["gyro"])
        if use_lines:
            white = meas.get("white", ())
            for k in meas.get("line_changes", ()):
                self.update_line_crossing(
                    self.reflectance_offsets[k],
                    white[k],
                    noise_scale=line_noise_scale,
                    suppress_heading_update=suppress_heading_update,
                )
        if use_ranges:
            for sensor_spec, r in zip(self.tof_sensors, meas.get("tof", ())):
                if r is None:
                    continue
                fx, fy, ang = sensor_spec
                self.update_range_wall(
                    (fx, fy),
                    ang,
                    r,
                    barriers=self.barriers,
                    range_noise_in=TOF_RANGE_NOISE_IN,
                    gate_sigma=TOF_GATE_SIGMA,
                    max_range_in=self.tof_max_in,
                    fov_cone_deg=fov_cone_deg,
                    subray_count=subray_count,
                    max_h2_jac=max_h2_jac,
                    suppress_heading_update=suppress_heading_update,
                )

    def _point_inside_any_barrier_pad(self, px, py, pad_in=1.0):
        if px < 1.0 + pad_in or px > 95.0 - pad_in or py < 1.0 + pad_in or py > 47.0 - pad_in:
            return True
        for ax0, ay0, ax1, ay1, _bidx in self._aabbs:
            if px >= ax0 - pad_in and px <= ax1 + pad_in and py >= ay0 - pad_in and py <= ay1 + pad_in:
                return True
        return False

    def _score_tof_candidate(self, cx, cy, cth, ray_samples, barriers, max_range_in, fov_cone_deg, subray_count):
        c = math.cos(cth)
        s = math.sin(cth)
        use_cone = _is_finite(fov_cone_deg) and fov_cone_deg > 0.0 and subray_count > 1
        half_cone = (0.5 * fov_cone_deg * DEG_TO_RAD) if use_cone else 0.0
        inliers = 0
        cost = 0.0
        for rs in ray_samples:
            if isinstance(rs, dict):
                ol = rs["origin_local_in"]
                ox_l, oy_l = float(ol[0]), float(ol[1])
                al = float(rs["angle_local_rad"])
                meas = float(rs["range_in"])
            else:
                ox_l, oy_l, al, meas = float(rs[0]), float(rs[1]), float(rs[2]), float(rs[3])
            rox = cx + ox_l * c - oy_l * s
            roy = cy + ox_l * s + oy_l * c
            pred = -1.0
            if use_cone:
                best_d = float("inf")
                base_ang = cth + al
                for si in range(subray_count):
                    frac = -1.0 + 2.0 * float(si) / float(subray_count - 1)
                    hit = self._ray_cast_barriers_fast(rox, roy, base_ang + frac * half_cone, barriers, max_range_in)
                    if hit is not None and hit[0] < best_d:
                        best_d = hit[0]
                if not math.isinf(best_d):
                    pred = best_d
            else:
                hit = self._ray_cast_barriers_fast(rox, roy, cth + al, barriers, max_range_in)
                if hit is not None:
                    pred = hit[0]
            if pred < 0.0:
                cost += 2.5
                continue
            err = abs(meas - pred)
            if err <= 1.5:
                inliers += 1
            cost += err if err < 2.5 else 2.5
        return inliers, cost

    def recover_yaw_from_tof_rays(
        self,
        ray_samples,
        barriers=None,
        max_range_in=None,
        fov_cone_deg=0.0,
        subray_count=1,
    ):
        use_barriers = self.barriers if barriers is None else barriers
        eff_max = self.tof_max_in if max_range_in is None else float(max_range_in)
        n_rays = len(ray_samples)
        if n_rays < 4 or not self._ensure_barrier_cache(use_barriers):
            return {"applied": False, "reason": "insufficient_rays"}

        cov_xy_tr = self.P[0][0] + self.P[1][1]
        p_th = self.P[2][2]
        unbounded_cov = cov_xy_tr > 25.0 or p_th > 1.0
        cur_x, cur_y, cur_th = self.x[0], self.x[1], self.x[2]
        cur_inliers, cur_cost = self._score_tof_candidate(
            cur_x, cur_y, cur_th, ray_samples, use_barriers, eff_max, fov_cone_deg, subray_count
        )

        if not unbounded_cov and cur_inliers >= max(4, n_rays - 1) and cur_cost <= 1.25 * float(n_rays):
            return {
                "applied": False,
                "reason": "already_consistent",
                "cur_inliers": cur_inliers,
                "best_inliers": cur_inliers,
            }

        inf = float("inf")
        sec_inliers = [-1] * 12
        sec_scores = [inf] * 12
        sec_yaws = [0.0] * 12

        cur_bin = _yaw_sector_bin(cur_th)
        sec_inliers[cur_bin] = cur_inliers
        sec_scores[cur_bin] = cur_cost
        sec_yaws[cur_bin] = cur_th

        allow_wide_yaw = unbounded_cov and cur_inliers <= 1
        pure_best_inliers = cur_inliers
        pure_best_score = cur_cost
        pure_best_pose = (cur_x, cur_y, cur_th)

        if not self._point_inside_any_barrier_pad(cur_x, cur_y, 1.0):
            for deg_i in range(-25, 26):
                dyaw = float(deg_i * 3) * DEG_TO_RAD
                cth = geom.wrap(cur_th + dyaw)
                inl, cost = self._score_tof_candidate(
                    cur_x, cur_y, cth, ray_samples, use_barriers, eff_max, fov_cone_deg, subray_count
                )
                sc = cost + _recovery_prior_penalty(abs(dyaw), 0.0, unbounded_cov)
                b = _yaw_sector_bin(cth)
                if sc < sec_scores[b]:
                    sec_inliers[b] = inl
                    sec_scores[b] = sc
                    sec_yaws[b] = cth
                if inl >= 4 and sc < pure_best_score:
                    pure_best_inliers = inl
                    pure_best_score = sc
                    pure_best_pose = (cur_x, cur_y, cth)
            if allow_wide_yaw and pure_best_inliers < n_rays:
                for deg_w in range(-36, 37):
                    if abs(deg_w * 5) <= 75:
                        continue
                    dyaw_w = float(deg_w * 5) * DEG_TO_RAD
                    cth_w = geom.wrap(cur_th + dyaw_w)
                    inl_w, cost_w = self._score_tof_candidate(
                        cur_x, cur_y, cth_w, ray_samples, use_barriers, eff_max, fov_cone_deg, subray_count
                    )
                    sc_w = cost_w + _recovery_prior_penalty(abs(dyaw_w), 0.0, unbounded_cov)
                    bw = _yaw_sector_bin(cth_w)
                    if sc_w < sec_scores[bw]:
                        sec_inliers[bw] = inl_w
                        sec_scores[bw] = sc_w
                        sec_yaws[bw] = cth_w
                    if inl_w >= 4 and sc_w < pure_best_score:
                        pure_best_inliers = inl_w
                        pure_best_score = sc_w
                        pure_best_pose = (cur_x, cur_y, cth_w)

        if pure_best_inliers >= 4:
            pure_center_th = pure_best_pose[2]
            for fdeg in range(-3, 4):
                cth_f = geom.wrap(pure_center_th + float(fdeg) * DEG_TO_RAD)
                dth_tot = abs(geom.wrap(cth_f - cur_th))
                if (not allow_wide_yaw) and dth_tot > 78.0 * DEG_TO_RAD:
                    continue
                inl_f, cost_f = self._score_tof_candidate(
                    cur_x, cur_y, cth_f, ray_samples, use_barriers, eff_max, fov_cone_deg, subray_count
                )
                sc_f = cost_f + _recovery_prior_penalty(dth_tot, 0.0, unbounded_cov)
                bf = _yaw_sector_bin(cth_f)
                if sc_f < sec_scores[bf]:
                    sec_inliers[bf] = inl_f
                    sec_scores[bf] = sc_f
                    sec_yaws[bf] = cth_f
                if inl_f >= 4 and sc_f < pure_best_score:
                    pure_best_inliers = inl_f
                    pure_best_score = sc_f
                    pure_best_pose = (cur_x, cur_y, cth_f)

        best_pose = pure_best_pose
        best_inliers = pure_best_inliers
        best_score = pure_best_score

        if pure_best_inliers < n_rays or pure_best_score > 0.35 * float(n_rays):
            for shx, shy in ((-2.0, 0.0), (2.0, 0.0), (0.0, -2.0), (0.0, 2.0)):
                cx = cur_x + shx
                cy = cur_y + shy
                if self._point_inside_any_barrier_pad(cx, cy, 1.0):
                    continue
                sh_len = geom.hypot2(shx, shy)
                for deg_i in range(-25, 26):
                    dyaw = float(deg_i * 3) * DEG_TO_RAD
                    cth = geom.wrap(cur_th + dyaw)
                    inl, cost = self._score_tof_candidate(
                        cx, cy, cth, ray_samples, use_barriers, eff_max, fov_cone_deg, subray_count
                    )
                    sc = cost + _recovery_prior_penalty(abs(dyaw), sh_len, unbounded_cov)
                    bs = _yaw_sector_bin(cth)
                    if sc < sec_scores[bs]:
                        sec_inliers[bs] = inl
                        sec_scores[bs] = sc
                        sec_yaws[bs] = cth
                    if inl >= 4 and sc < best_score:
                        best_inliers = inl
                        best_score = sc
                        best_pose = (cx, cy, cth)

            if best_inliers < 4 and unbounded_cov:
                deg_ci_lim = 12 if allow_wide_yaw else 5
                for shx, shy in ((-5.0, 0.0), (5.0, 0.0), (0.0, -5.0), (0.0, 5.0), (-10.0, 0.0), (10.0, 0.0)):
                    cxc = cur_x + shx
                    cyc = cur_y + shy
                    if cxc < 3.0 or cxc > 93.0 or cyc < 3.0 or cyc > 45.0:
                        continue
                    if self._point_inside_any_barrier_pad(cxc, cyc, 1.0):
                        continue
                    shc_len = geom.hypot2(shx, shy)
                    for deg_ci in range(-deg_ci_lim, deg_ci_lim + 1):
                        dyawc = float(deg_ci * 15) * DEG_TO_RAD
                        cthc = geom.wrap(cur_th + dyawc)
                        inlc, costc = self._score_tof_candidate(
                            cxc, cyc, cthc, ray_samples, use_barriers, eff_max, fov_cone_deg, subray_count
                        )
                        scc = costc + _recovery_prior_penalty(abs(dyawc), shc_len, unbounded_cov)
                        bc = _yaw_sector_bin(cthc)
                        if scc < sec_scores[bc]:
                            sec_inliers[bc] = inlc
                            sec_scores[bc] = scc
                            sec_yaws[bc] = cthc
                        if inlc >= 4 and scc < best_score:
                            best_inliers = inlc
                            best_score = scc
                            best_pose = (cxc, cyc, cthc)

            if best_inliers >= 4:
                cbx, cby, cbth = best_pose
                for dx_i in range(-1, 2):
                    for dy_i in range(-1, 2):
                        fx = cbx + float(dx_i) * 0.75
                        fy = cby + float(dy_i) * 0.75
                        if self._point_inside_any_barrier_pad(fx, fy, 1.0):
                            continue
                        dxy_tot = geom.hypot2(fx - cur_x, fy - cur_y)
                        for fdeg in range(-3, 4):
                            cth_f = geom.wrap(cbth + float(fdeg) * DEG_TO_RAD)
                            dth_tot = abs(geom.wrap(cth_f - cur_th))
                            if (not allow_wide_yaw) and dth_tot > 78.0 * DEG_TO_RAD:
                                continue
                            inl_f, cost_f = self._score_tof_candidate(
                                fx, fy, cth_f, ray_samples, use_barriers, eff_max, fov_cone_deg, subray_count
                            )
                            sc_f = cost_f + _recovery_prior_penalty(dth_tot, dxy_tot, unbounded_cov)
                            if inl_f >= 4 and sc_f < best_score:
                                best_inliers = inl_f
                                best_score = sc_f
                                best_pose = (fx, fy, cth_f)

        ru_inliers = -1
        ru_score = inf
        for bi in range(12):
            if sec_inliers[bi] < 0:
                continue
            if abs(geom.wrap(sec_yaws[bi] - best_pose[2])) < 30.0 * DEG_TO_RAD:
                continue
            if sec_scores[bi] < ru_score:
                ru_inliers = sec_inliers[bi]
                ru_score = sec_scores[bi]

        yaw_shift_abs = abs(geom.wrap(best_pose[2] - cur_th))
        is_large_flip = yaw_shift_abs > 0.5 * math.pi
        if is_large_flip and not allow_wide_yaw:
            return {
                "applied": False,
                "reason": "blocked_large_flip",
                "cur_inliers": cur_inliers,
                "best_inliers": best_inliers,
                "runner_up_inliers": ru_inliers,
            }
        is_big_jump = yaw_shift_abs > 40.0 * DEG_TO_RAD
        majority_inliers = max(4, int(math.ceil(0.75 * float(n_rays))))
        req_inliers = max(4, n_rays - 1) if is_large_flip else (majority_inliers if is_big_jump else 4)
        req_cost_drop = 1.50 if is_large_flip else (1.20 if is_big_jump else 0.75)
        req_ru_margin = 1.00 if is_large_flip else (0.75 if is_big_jump else 0.45)
        min_inlier_gain = 2 if (is_big_jump and not unbounded_cov and cur_inliers >= 2) else 0

        improved = (
            best_inliers >= req_inliers
            and best_score < cur_cost - req_cost_drop
            and best_inliers >= cur_inliers + min_inlier_gain
        )
        unique_margin = (ru_inliers < 0) or (best_score <= ru_score - req_ru_margin)
        if not improved or not unique_margin:
            return {
                "applied": False,
                "reason": "ambiguous_mode" if (improved and not unique_margin) else "no_improvement",
                "cur_inliers": cur_inliers,
                "best_inliers": best_inliers,
                "runner_up_inliers": ru_inliers,
            }

        self.x[0], self.x[1], self.x[2] = best_pose[0], best_pose[1], best_pose[2]
        self.before = best_pose
        self.after = best_pose
        post_pxy = _clamp(max(self.P[0][0], self.P[1][1]), 1.5, 2.5)
        post_pth = _clamp(self.P[2][2], 0.08, 0.15)
        post_pb = max(1e-6, self.P[3][3])
        self.P = [
            [post_pxy, 0.0, 0.0, 0.0],
            [0.0, post_pxy, 0.0, 0.0],
            [0.0, 0.0, post_pth, 0.0],
            [0.0, 0.0, 0.0, post_pb],
        ]
        return {
            "applied": True,
            "pose_in": best_pose,
            "cur_inliers": cur_inliers,
            "best_inliers": best_inliers,
            "runner_up_inliers": ru_inliers,
            "yaw_shift_deg": geom.wrap(best_pose[2] - cur_th) * RAD_TO_DEG,
        }

    def _scalar_update_4(self, h0, h1, h2, h3, innov, r_var, gate_sigma):
        if not (_is_finite(innov) and _is_finite(r_var)) or r_var <= 0.0:
            return False
        r0, r1, r2, r3 = self.P[0], self.P[1], self.P[2], self.P[3]
        p00, p01, p02, p03 = r0[0], r0[1], r0[2], r0[3]
        p10, p11, p12, p13 = r1[0], r1[1], r1[2], r1[3]
        p20, p21, p22, p23 = r2[0], r2[1], r2[2], r2[3]
        p30, p31, p32, p33 = r3[0], r3[1], r3[2], r3[3]

        ph0 = p00 * h0 + p01 * h1 + p02 * h2 + p03 * h3
        ph1 = p10 * h0 + p11 * h1 + p12 * h2 + p13 * h3
        ph2 = p20 * h0 + p21 * h1 + p22 * h2 + p23 * h3
        ph3 = p30 * h0 + p31 * h1 + p32 * h2 + p33 * h3

        S = r_var + h0 * ph0 + h1 * ph1 + h2 * ph2 + h3 * ph3
        if not _is_finite(S) or S <= 1e-12 or S < 0.9 * r_var:
            return False
        if innov * innov > gate_sigma * gate_sigma * S:
            return False

        inv_s = 1.0 / S
        k0 = ph0 * inv_s
        k1 = ph1 * inv_s
        k2 = ph2 * inv_s
        k3 = ph3 * inv_s

        # Unrolled Joseph stabilized covariance update:
        # P_new = (I - K*H) * P * (I - K*H)^T + K * r_var * K^T
        hp0 = h0 * p00 + h1 * p10 + h2 * p20 + h3 * p30
        hp1 = h0 * p01 + h1 * p11 + h2 * p21 + h3 * p31
        hp2 = h0 * p02 + h1 * p12 + h2 * p22 + h3 * p32
        hp3 = h0 * p03 + h1 * p13 + h2 * p23 + h3 * p33

        b00 = p00 - k0 * hp0
        b01 = p01 - k0 * hp1
        b02 = p02 - k0 * hp2
        b03 = p03 - k0 * hp3
        b10 = p10 - k1 * hp0
        b11 = p11 - k1 * hp1
        b12 = p12 - k1 * hp2
        b13 = p13 - k1 * hp3
        b20 = p20 - k2 * hp0
        b21 = p21 - k2 * hp1
        b22 = p22 - k2 * hp2
        b23 = p23 - k2 * hp3
        b30 = p30 - k3 * hp0
        b31 = p31 - k3 * hp1
        b32 = p32 - k3 * hp2
        b33 = p33 - k3 * hp3

        bh0 = b00 * h0 + b01 * h1 + b02 * h2 + b03 * h3
        bh1 = b10 * h0 + b11 * h1 + b12 * h2 + b13 * h3
        bh2 = b20 * h0 + b21 * h1 + b22 * h2 + b23 * h3
        bh3 = b30 * h0 + b31 * h1 + b32 * h2 + b33 * h3

        n00 = b00 - k0 * bh0 + k0 * r_var * k0
        n01 = b01 - k1 * bh0 + k0 * r_var * k1
        n02 = b02 - k2 * bh0 + k0 * r_var * k2
        n03 = b03 - k3 * bh0 + k0 * r_var * k3

        n10 = b10 - k0 * bh1 + k1 * r_var * k0
        n11 = b11 - k1 * bh1 + k1 * r_var * k1
        n12 = b12 - k2 * bh1 + k1 * r_var * k2
        n13 = b13 - k3 * bh1 + k1 * r_var * k3

        n20 = b20 - k0 * bh2 + k2 * r_var * k0
        n21 = b21 - k1 * bh2 + k2 * r_var * k1
        n22 = b22 - k2 * bh2 + k2 * r_var * k2
        n23 = b23 - k3 * bh2 + k2 * r_var * k3

        n30 = b30 - k0 * bh3 + k3 * r_var * k0
        n31 = b31 - k1 * bh3 + k3 * r_var * k1
        n32 = b32 - k2 * bh3 + k3 * r_var * k2
        n33 = b33 - k3 * bh3 + k3 * r_var * k3

        if (
            not (_is_finite(n00) and _is_finite(n11) and _is_finite(n22) and _is_finite(n33))
            or n00 <= 0.0
            or n11 <= 0.0
            or n22 <= 0.0
            or n33 < 0.0
        ):
            return False

        self.x[0] += k0 * innov
        self.x[1] += k1 * innov
        self.x[2] = geom.wrap(self.x[2] + k2 * innov)
        self.x[3] += k3 * innov

        s01 = 0.5 * (n01 + n10)
        s02 = 0.5 * (n02 + n20)
        s03 = 0.5 * (n03 + n30)
        s12 = 0.5 * (n12 + n21)
        s13 = 0.5 * (n13 + n31)
        s23 = 0.5 * (n23 + n32)
        r0[0], r0[1], r0[2], r0[3] = n00, s01, s02, s03
        r1[0], r1[1], r1[2], r1[3] = s01, n11, s12, s13
        r2[0], r2[1], r2[2], r2[3] = s02, s12, n22, s23
        r3[0], r3[1], r3[2], r3[3] = s03, s13, s23, n33
        return True
