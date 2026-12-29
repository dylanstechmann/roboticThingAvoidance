# Additive end-to-end Pico 2 (RP2350) mission stack combining CalibratedRunner,
# EstimatorBoardV2, MissionDriver, and RT10 route tables without mutating any
# sealed legacy firmware file.
#
# Consumes Godot-exported config_sim_export.py, field_tables_sim_export.py, and
# routes/*.rt bundles directly while staying strictly MicroPython RP2350 clean.
# Emits schemas/telemetry-v1.json (via CalibratedRunner.log) and
# schemas/mission-log-v1.json (via MissionLogV2).
#
# Not flashed or validated on physical hardware; synthetic host/simulator parity only.
import json
import math

import config
from estimator_v2 import EstimatorBoardV2
import field_tables
from mission_driver import MissionDriver, wrap
from packed_log import PackedRecords, PackedTelemetry
import route_store
from runner_cal import CalibratedRunner

IN_TO_M = 0.0254
M_TO_IN = 1.0 / 0.0254
TWO_PI = 2.0 * math.pi
PHASE_TO_OBS_INDEX = {
    "WAIT_START": 0,
    "ENTER": 1,
    "LAP": 2,
    "TO_PIT": 3,
    "EXCHANGE": 4,
    "EXIT_PIT": 5,
    "PARK": 6,
    "DONE": 7,
    "STOPPED": 8,
}


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def _hypot(dx, dy):
    return math.sqrt(dx * dx + dy * dy)


def _is_finite(v):
    return not math.isnan(v) and not math.isinf(v)


def eval_rl_policy_v2(weights, obs, arch="linear", hidden_dim=0):
    """MicroPython-safe evaluator for rl-policy/1 (38 weights) or rl-policy/2 (18->H->2 tanh MLP)."""
    n_obs = len(obs)
    if arch == "mlp" and hidden_dim >= 2:
        h = int(hidden_dim)
        w1_end = h * n_obs
        b1_end = w1_end + h
        w2_end = b1_end + 2 * h
        hid = [0.0] * h
        for i in range(h):
            base = i * n_obs
            acc = weights[w1_end + i]
            for j in range(n_obs):
                acc += weights[base + j] * obs[j]
            hid[i] = math.tanh(acc)
        v_acc = weights[w2_end]
        w_acc = weights[w2_end + 1]
        for i in range(h):
            v_acc += weights[b1_end + i] * hid[i]
            w_acc += weights[b1_end + h + i] * hid[i]
        return math.tanh(v_acc), math.tanh(w_acc)
    v_acc = weights[n_obs]
    w_acc = weights[2 * n_obs + 1]
    w_off = n_obs + 1
    for j in range(n_obs):
        oj = obs[j]
        v_acc += weights[j] * oj
        w_acc += weights[w_off + j] * oj
    return math.tanh(v_acc), math.tanh(w_acc)


class RouteTrackerV2:
    """Pure-pursuit + heading-error path tracker over RT10 float32 route tables."""

    def __init__(
        self,
        table,
        lookahead_in=5.5,
        kp_heading=2.4,
        max_yaw_rad_s=2.4,
        min_speed_in_s=3.5,
        arrival_in=1.5,
    ):
        self.xs = table["x"]
        self.ys = table["y"]
        self.headings = table["heading"]
        self.curvatures = table["curvature"]
        self.speeds = table["speed"]
        self.step_in = float(table.get("step_in", 0.5))
        if self.step_in <= 1e-6:
            self.step_in = 0.5
        self.count = len(self.xs)
        self.lookahead_in = float(lookahead_in)
        self.kp_heading = float(kp_heading)
        self.max_yaw_rad_s = float(max_yaw_rad_s)
        self.min_speed_in_s = float(min_speed_in_s)
        self.arrival_in = float(arrival_in)
        self.idx = 0

    def _advance_nearest(self, x, y, window=60):
        if self.count <= 0:
            return 0
        end = self.idx + window
        if end > self.count:
            end = self.count
        best = self.idx
        best_d2 = 1e30
        for i in range(self.idx, end):
            dx = self.xs[i] - x
            dy = self.ys[i] - y
            d2 = dx * dx + dy * dy
            if d2 < best_d2:
                best_d2 = d2
                best = i
        self.idx = best
        return best

    def command(self, x, y, heading):
        """Return (speed_in_s, yaw_rate_rad_s, done) matching MissionDriver contract."""
        if self.count <= 0:
            return 0.0, 0.0, True
        cur = self._advance_nearest(x, y)
        end_dist = _hypot(self.xs[self.count - 1] - x, self.ys[self.count - 1] - y)
        if cur >= self.count - 2 and end_dist <= self.arrival_in:
            return 0.0, 0.0, True

        la_steps = int(self.lookahead_in / self.step_in)
        if la_steps < 1:
            la_steps = 1
        tgt = cur + la_steps
        if tgt >= self.count:
            tgt = self.count - 1

        dx = self.xs[tgt] - x
        dy = self.ys[tgt] - y
        dist = _hypot(dx, dy)
        if dist <= 1e-6:
            desired_heading = self.headings[tgt]
        else:
            desired_heading = math.atan2(dy, dx)
        err = wrap(desired_heading - heading)

        base_speed = float(self.speeds[cur])
        if base_speed < self.min_speed_in_s:
            base_speed = self.min_speed_in_s
        # Slow cleanly near final waypoint and on tight heading errors
        if end_dist < 6.0:
            scale_end = _clamp(end_dist / 6.0, 0.35, 1.0)
            base_speed *= scale_end
        align_scale = _clamp(math.cos(err), 0.25, 1.0)
        speed = base_speed * align_scale

        curv_ff = float(self.curvatures[cur]) * speed
        yaw_rate = _clamp(curv_ff + self.kp_heading * err, -self.max_yaw_rad_s, self.max_yaw_rad_s)
        return speed, yaw_rate, False


class RlPolicyTrackerV2(RouteTrackerV2):
    """MicroPython-safe closed-loop RL policy tracker over RT10 routes + onboard sensors.

    Builds the canonical 18-dimensional ego observation matching Arena Sim
    MissionController.build_observation() and evaluates rl-policy/1 or rl-policy/2
    weights via eval_rl_policy_v2().
    """

    def __init__(
        self,
        table,
        policy,
        max_speed_in_s=24.0,
        max_yaw_rad_s=4.5,
        lookahead_in=4.0,
        arrival_in=1.5,
    ):
        RouteTrackerV2.__init__(
            self,
            table,
            lookahead_in=lookahead_in,
            max_yaw_rad_s=max_yaw_rad_s,
            arrival_in=arrival_in,
        )
        self.weights = list(policy["weights"])
        self.arch = str(policy.get("arch", "linear"))
        self.hidden_dim = int(policy.get("hidden_dim", 0))
        self.max_speed_in_s = float(max_speed_in_s)
        if self.max_speed_in_s <= 1e-6:
            self.max_speed_in_s = 24.0
        self._v_in_s = 0.0
        self._w_rad_s = 0.0
        self._nearest_in = 96.0
        self._phase = "ENTER"
        self._laps = 0
        self._box_id = 1
        self._flag_up = False
        self._t_s = 0.0
        self._in_contact = False

    def update_context(
        self,
        v_in_s,
        w_rad_s,
        tof_readings,
        phase,
        laps,
        box_id,
        flag_up,
        t_s,
        in_contact,
    ):
        self._v_in_s = float(v_in_s)
        self._w_rad_s = float(w_rad_s)
        nearest = 96.0
        if tof_readings is not None:
            for r in tof_readings:
                if r is not None:
                    rv = float(r)
                    if _is_finite(rv) and rv > 0.0 and rv < nearest:
                        nearest = rv
        self._nearest_in = nearest
        self._phase = str(phase)
        self._laps = int(laps)
        self._box_id = int(box_id)
        self._flag_up = bool(flag_up)
        self._t_s = float(t_s)
        self._in_contact = bool(in_contact)

    def build_observation(self, x, y, heading, cur=None):
        if cur is None:
            cur = self._advance_nearest(x, y)
        la_steps = int(self.lookahead_in / self.step_in)
        if la_steps < 1:
            la_steps = 1
        tgt = cur + la_steps
        if tgt >= self.count:
            tgt = self.count - 1
        tx = self.xs[tgt]
        ty = self.ys[tgt]
        rem_steps = (self.count - 1) - cur
        if rem_steps < 0:
            rem_steps = 0
        remaining = float(rem_steps) * self.step_in

        c = math.cos(-heading)
        s = math.sin(-heading)
        rx = tx - x
        ry = ty - y
        lx = c * rx - s * ry
        ly = s * rx + c * ry

        phase_idx = PHASE_TO_OBS_INDEX.get(self._phase, 1)
        rem_norm = remaining / 200.0
        if rem_norm > 1.0:
            rem_norm = 1.0
        near_norm = self._nearest_in / 48.0
        if near_norm > 1.0:
            near_norm = 1.0
        return [
            x / 96.0,
            y / 48.0,
            math.sin(heading),
            math.cos(heading),
            self._v_in_s / self.max_speed_in_s,
            self._w_rad_s / self.max_yaw_rad_s,
            lx / 10.0,
            ly / 10.0,
            math.atan2(ly, lx) / math.pi,
            rem_norm,
            float(phase_idx) / 9.0,
            float(self._laps) / 3.0,
            float(self._box_id) / 3.0,
            1.0 if self._flag_up else 0.0,
            self._t_s / 180.0,
            near_norm,
            1.0,
            1.0 if self._in_contact else 0.0,
        ]

    def command(self, x, y, heading):
        if self.count <= 0:
            return 0.0, 0.0, True
        cur = self._advance_nearest(x, y)
        end_dist = _hypot(self.xs[self.count - 1] - x, self.ys[self.count - 1] - y)
        if cur >= self.count - 2 and end_dist <= self.arrival_in:
            return 0.0, 0.0, True
        obs = self.build_observation(x, y, heading, cur=cur)
        v_norm, w_norm = eval_rl_policy_v2(
            self.weights, obs, arch=self.arch, hidden_dim=self.hidden_dim
        )
        speed = _clamp(v_norm * self.max_speed_in_s, -self.max_speed_in_s, self.max_speed_in_s)
        yaw_rate = _clamp(w_norm * self.max_yaw_rad_s, -self.max_yaw_rad_s, self.max_yaw_rad_s)
        return speed, yaw_rate, False


class MissionSupervisorV2:
    """MicroPython-safe mission phase supervisor compatible with MissionDriver."""

    def __init__(
        self,
        auto_stop_s=178.0,
        exchange_s=8.0,
        lap_length_m=4.95,
        lap_tol=0.15,
        has_pickup=True,
        default_box=1,
    ):
        self.auto_stop_s = float(auto_stop_s)
        self.exchange_s = float(exchange_s)
        self.lap_length_m = float(lap_length_m)
        self.lap_tol = float(lap_tol)
        self.has_pickup = bool(has_pickup)
        self.state = "WAIT_START"
        self.laps = 0
        self.assigned_box = int(default_box)
        self.start_s = None
        self.exchange_start_s = None
        self.lap_ref_odo_m = 0.0
        self.exchange_done = False
        self.flag_up = False
        self.stop_reason = None
        self.received = {}

    def update(self, now_s, obs):
        self.received = obs
        if self.state in ("DONE", "STOPPED"):
            return self._snapshot("stop", 0.0)

        if obs.get("estop"):
            self.state = "STOPPED"
            self.stop_reason = "estop"
            return self._snapshot("stop", 0.0)

        if self.start_s is not None and (now_s - self.start_s) >= self.auto_stop_s:
            self.state = "STOPPED"
            self.stop_reason = "auto_stop"
            return self._snapshot("stop", 0.0)

        tag_box = obs.get("apriltag_box")
        if tag_box in (1, 2, 3):
            self.assigned_box = int(tag_box)

        odo_m = float(obs.get("odometry_m", 0.0))

        if self.state == "WAIT_START":
            if obs.get("start_signal", False):
                self.start_s = now_s
                self.lap_ref_odo_m = odo_m
                self.state = "ENTER"
            else:
                return self._snapshot("stop", 0.0)
        elif self.state == "ENTER":
            if obs.get("checker_crossing", False):
                self.lap_ref_odo_m = odo_m
                self.state = "LAP"
        elif self.state == "LAP":
            min_lap_m = (1.0 - self.lap_tol) * self.lap_length_m * 0.5
            if obs.get("checker_crossing", False) and (odo_m - self.lap_ref_odo_m) >= min_lap_m:
                self.laps += 1
                self.lap_ref_odo_m = odo_m
                if self.laps >= 3:
                    self.state = "PARK"
                elif self.laps == 2:
                    self.flag_up = True
                    if self.has_pickup:
                        self.state = "TO_PIT"
        elif self.state == "TO_PIT":
            if obs.get("at_pit_box", False):
                if self.has_pickup:
                    self.exchange_start_s = now_s
                    self.state = "EXCHANGE"
                else:
                    self.state = "EXIT_PIT"
        elif self.state == "EXCHANGE":
            if self.exchange_start_s is not None and (now_s - self.exchange_start_s) >= self.exchange_s:
                self.exchange_done = True
                self.state = "EXIT_PIT"
            else:
                return self._snapshot("stop", 0.0)
        elif self.state == "EXIT_PIT":
            if obs.get("checker_crossing", False):
                self.lap_ref_odo_m = odo_m
                self.state = "LAP"
        elif self.state == "PARK":
            if obs.get("in_assigned_box", False):
                self.state = "DONE"
                return self._snapshot("stop", 0.0)

        if obs.get("recover", False):
            return self._snapshot("recover", 0.5)
        speed_scale = 0.7 if self.state in ("TO_PIT", "EXIT_PIT", "PARK") else 1.0
        return self._snapshot("drive", speed_scale)

    def _snapshot(self, motion, speed_scale):
        return {
            "state": self.state,
            "laps": self.laps,
            "assigned_box": self.assigned_box,
            "motion": motion,
            "speed_scale": speed_scale,
            "exchange_done": self.exchange_done,
            "flag_up": self.flag_up,
            "stop_reason": self.stop_reason,
        }


# One 40-byte record: time (0.1 ms), encoder counts (2), gyro, white mask, changes mask, state, observations,
# ranges (4, in 1/500 in), odometry (m), pose (3).
_RECORD = "<ihhfBBBBHHHHffff"
_WHITE_COUNT = 8
_TOF_COUNT = 4
_TOF_STEPS_PER_IN = 500  # 0.002 in; the sensors resolve about 0.04 in
_NO_RANGE = 0xFFFF
_MAX_OBSERVATION_SETS = 255
# Kept free for the control loop, which makes about 40 KB of garbage between two collections and loads the
# route tables (about 15 KB) while driving.
RESERVED_BYTES = 96 * 1024


def _mask(flags):
    bits = 0
    for k in range(min(len(flags), _WHITE_COUNT)):
        if flags[k]:
            bits |= 1 << k
    return bits


class MissionLogV2:
    """Mission log for schemas/mission-log-v1.json, in memory that is reserved before the robot moves.

    A replay starts from the start pose, so a full log keeps the beginning and counts what it could not keep
    in `dropped`. On the board it holds fewer records than asked for if more would not leave RESERVED_BYTES.
    """

    def __init__(
        self,
        start_pose,
        dt_s=0.05,
        preset="mission_v2",
        lap_length_m=4.95,
        stop_at_s=178.0,
        sensing="full",
        capacity=None,
    ):
        self.header = {
            "v": 1,
            "log": "mission",
            "start_pose": [round(float(start_pose[0]), 4), round(float(start_pose[1]), 4), round(float(start_pose[2]), 5)],
            "dt_s": round(float(dt_s), 5),
            "preset": str(preset),
            "lap_length_m": round(float(lap_length_m), 4),
            "stop_at_s": round(float(stop_at_s), 3),
            "sensing": str(sensing),
        }
        whole_match = int(stop_at_s / dt_s) + 1
        self.rows = PackedRecords(_RECORD, whole_match if capacity is None else int(capacity), RESERVED_BYTES)
        self.size = 0
        self.dropped = 0
        self._states = [None]
        self._observations = [{}]  # each distinct set once; records refer to it by index
        self._last_observations = 0

    def _observations_index(self, obs):
        if obs != self._observations[self._last_observations]:
            if obs in self._observations:
                self._last_observations = self._observations.index(obs)
            elif len(self._observations) < _MAX_OBSERVATION_SETS:
                self._observations.append(obs)
                self._last_observations = len(self._observations) - 1
            else:
                return None
        return self._last_observations

    def record(self, t_s, enc_delta, gyro, white, changes, tof, obs, state, pose):
        """Keep one tick. `obs` is what the supervisor received; its odometry_m may change every tick."""
        observations = {k: v for k, v in obs.items() if k != "odometry_m"}
        index = None if self.dropped or self.size >= self.rows.capacity else self._observations_index(observations)
        if index is None:
            self.dropped += 1
            return
        if state not in self._states:
            self._states.append(state)
        changed = 0
        for k in changes:
            changed |= 1 << k
        ranges = [_NO_RANGE] * _TOF_COUNT
        for k in range(min(len(tof), _TOF_COUNT)):
            if tof[k] is not None and _is_finite(tof[k]):
                ranges[k] = _clamp(int(round(tof[k] * _TOF_STEPS_PER_IN)), 0, _NO_RANGE - 1)
        x, y, heading = (float("nan"), 0.0, 0.0) if pose is None else pose
        self.rows.put(
            self.size,
            int(round(t_s * 10000)),
            _clamp(int(enc_delta[0]), -32768, 32767),
            _clamp(int(enc_delta[1]), -32768, 32767),
            gyro,
            _mask(white),
            changed & 0xFF,
            self._states.index(state),
            index,
            ranges[0],
            ranges[1],
            ranges[2],
            ranges[3],
            obs.get("odometry_m", float("nan")),
            x,
            y,
            heading,
        )
        self.size += 1

    def item(self, n):
        """Record n as schemas/mission-log-v1.json describes it."""
        r = self.rows.get(n)
        obs = dict(self._observations[r[7]])
        if r[12] == r[12]:
            obs["odometry_m"] = round(r[12], 4)
        return {
            "v": 1,
            "seq": n,
            "t_s": round(r[0] / 10000, 4),
            "enc": [r[1], r[2]],
            "gyro": round(r[3], 5),
            "white": [bool(r[4] >> k & 1) for k in range(_WHITE_COUNT)],
            "changes": [k for k in range(_WHITE_COUNT) if r[5] >> k & 1],
            "tof": [None if d == _NO_RANGE else round(d / _TOF_STEPS_PER_IN, 3) for d in r[8:12]],
            "obs": obs,
            "state": self._states[r[6]],
            "pose": None if r[13] != r[13] else [round(r[13], 4), round(r[14], 4), round(r[15], 5)],
        }

    def dump(self, write_line, dumps=None):
        enc = json.dumps if dumps is None else dumps
        write_line(enc(self.header))
        for n in range(self.size):
            write_line(enc(self.item(n)))
        return 1 + self.size


class MissionSessionV2:
    """Closed-loop 200 Hz Pico 2 mission runtime tying CalibratedRunner + EstimatorBoardV2 + MissionDriver."""

    def __init__(
        self,
        hal,
        route_dir,
        start_pose=(8.6, 31.5, 0.0),
        cfg=None,
        tables=None,
        motor_cal=None,
        lap_route="lap",
        has_pickup=True,
        default_box=1,
        pit_boxes=None,
        control_decimation=10,
        quantize_pwm_16bit=True,
        telemetry_capacity=3000,
        mission_log_capacity=None,
        rl_policy=None,
    ):
        self.hal = hal
        self.cfg = config if cfg is None else cfg
        self.tables = field_tables if tables is None else tables
        self.route_dir = str(route_dir).rstrip("/")
        self.rl_policy = rl_policy
        self.control_decimation = int(control_decimation)
        if self.control_decimation < 1:
            self.control_decimation = 1
        self.pit_boxes = pit_boxes if pit_boxes is not None else {
            1: (1.5, 1.5, 15.7, 13.5),
            2: (1.5, 13.5, 15.7, 25.5),
            3: (1.5, 25.5, 15.7, 37.5),
        }

        self.runner = CalibratedRunner(
            hal,
            mode="DRIVE",
            telemetry_capacity=1,  # its telemetry is replaced below
            cfg=self.cfg,
            motor_cal=motor_cal,
            quantize_pwm_16bit=quantize_pwm_16bit,
            # Each estimator update makes about 40 KB of garbage. Halfway to the next one, the loop has time to catch up.
            collect_every=self.control_decimation,
            collect_after=self.control_decimation // 2,
        )
        self.estimator = EstimatorBoardV2(start_pose, tables=self.tables)
        wheel_r_in = float(getattr(self.cfg, "WHEEL_RADIUS_M", config.WHEEL_RADIUS_M)) * M_TO_IN
        cpr = int(getattr(self.cfg, "COUNTS_PER_OUTPUT_REV", config.COUNTS_PER_OUTPUT_REV))
        self.estimator.configure_wheel(wheel_r_in, cpr)
        self.wheel_r_m = float(getattr(self.cfg, "WHEEL_RADIUS_M", config.WHEEL_RADIUS_M))
        self.half_track_m = float(getattr(self.cfg, "HALF_TRACK_M", config.HALF_TRACK_M))
        max_rpm = float(getattr(self.cfg, "MAX_WHEEL_RPM", config.MAX_WHEEL_RPM))
        max_ws_m_s = (max_rpm / 60.0) * TWO_PI * self.wheel_r_m
        self._v_max_in_s = max_ws_m_s * M_TO_IN
        self._w_max_rad_s = max_ws_m_s / self.half_track_m if self.half_track_m > 1e-6 else 4.5
        self.cpr = cpr
        self.control_hz = int(getattr(self.cfg, "CONTROL_HZ", config.CONTROL_HZ))
        self.tick_dt_s = 1.0 / float(self.control_hz)
        self.outer_dt_s = self.tick_dt_s * float(self.control_decimation)

        auto_stop_s = float(getattr(self.cfg, "AUTO_STOP_MS", config.AUTO_STOP_MS)) / 1000.0
        self.supervisor = MissionSupervisorV2(
            auto_stop_s=auto_stop_s,
            has_pickup=has_pickup,
            default_box=default_box,
        )
        self._route_cache = {}
        self.driver = MissionDriver(
            self.supervisor,
            self._load_route,
            self._make_tracker,
            lap_route,
            in_box=self._in_assigned_box,
        )
        self.mission_log = MissionLogV2(
            start_pose,
            dt_s=self.outer_dt_s,
            preset="mission_v2",
            stop_at_s=auto_stop_s,
            sensing="full",
            capacity=mission_log_capacity,
        )
        # The mission log has its memory first, because it can hold the whole match and be replayed. Telemetry
        # keeps the newest records in what is left.
        self.runner.log = PackedTelemetry(telemetry_capacity, RESERVED_BYTES)

        self._prev_counts = hal.poll_encoders()
        self._outer_enc_acc = [0, 0]
        self._prev_white = [False] * len(self.estimator.reflectance_offsets)
        self._odometry_m = 0.0
        self._last_cmd_in_s = 0.0
        self._last_cmd_rad_s = 0.0
        self._outer_ticks = 0

    def _load_route(self, name):
        if name not in self._route_cache:
            path = self.route_dir + "/" + str(name) + ".rt"
            self._route_cache[name] = route_store.load(path)
        return self._route_cache[name]

    def _make_tracker(self, table):
        if self.rl_policy is not None:
            return RlPolicyTrackerV2(
                table,
                self.rl_policy,
                max_speed_in_s=self._v_max_in_s,
                max_yaw_rad_s=self._w_max_rad_s,
            )
        return RouteTrackerV2(table)

    def _in_assigned_box(self, pose, box_id):
        rect = self.pit_boxes.get(int(box_id))
        if rect is None:
            return True
        x, y, _th = pose
        return rect[0] <= x <= rect[2] and rect[1] <= y <= rect[3]

    def arm(self):
        self.runner.arm()
        self._prev_counts = self.hal.poll_encoders()
        self._outer_enc_acc = [0, 0]

    def step_tick(
        self,
        gyro_rad_s=0.0,
        tof_readings=None,
        white_readings=None,
        observations=None,
        in_contact=False,
    ):
        """Execute one 200 Hz tick; updates EKF + MissionDriver every control_decimation ticks."""
        now_ms = self.hal.ticks_ms()
        now_s = float(now_ms) / 1000.0
        counts = self.hal.poll_encoders()
        dl = counts[0] - self._prev_counts[0]
        dr = counts[1] - self._prev_counts[1]
        self._prev_counts = counts
        self._outer_enc_acc[0] += dl
        self._outer_enc_acc[1] += dr

        ds_m = 0.5 * float(dl + dr) * (TWO_PI * self.wheel_r_m / float(self.cpr))
        self._odometry_m += abs(ds_m)

        run_outer = (self.runner.tick % self.control_decimation) == 0
        if run_outer:
            enc_d = (self._outer_enc_acc[0], self._outer_enc_acc[1])
            self._outer_enc_acc = [0, 0]
            self.estimator.predict(enc_d, float(gyro_rad_s), self.outer_dt_s)
            if in_contact:
                self.estimator.inflate_contact_uncertainty(self.outer_dt_s)

            white = (
                [bool(w) for w in white_readings]
                if white_readings is not None
                else list(self._prev_white)
            )
            changes = []
            for idx in range(min(len(white), len(self._prev_white))):
                if white[idx] != self._prev_white[idx]:
                    changes.append(idx)
            self._prev_white = list(white)

            tof_list = (
                list(tof_readings)
                if tof_readings is not None
                else [None] * len(self.estimator.tof_sensors)
            )
            meas = {
                "encoder_delta": enc_d,
                "gyro": float(gyro_rad_s),
                "white": white,
                "line_changes": changes,
                "tof": tof_list,
            }
            self.estimator.correct(meas, suppress_heading_update=bool(in_contact))
            pose = self.estimator.pose()

            obs = {} if observations is None else dict(observations)
            if self.hal.estop_active() or self.hal.driver_fault():
                obs["estop"] = True
            if self.driver.tracker is not None and hasattr(self.driver.tracker, "update_context"):
                enc_ds_in = 0.5 * float(enc_d[0] + enc_d[1]) * (TWO_PI * self.wheel_r_m * M_TO_IN / float(self.cpr))
                meas_v_in_s = enc_ds_in / self.outer_dt_s if self.outer_dt_s > 1e-6 else 0.0
                self.driver.tracker.update_context(
                    meas_v_in_s,
                    float(gyro_rad_s),
                    tof_list,
                    self.supervisor.state,
                    self.supervisor.laps,
                    self.supervisor.assigned_box,
                    self.supervisor.laps >= 2,
                    now_s,
                    bool(in_contact),
                )
            v_in_s, w_rad_s = self.driver.step(now_s, pose, self._odometry_m, obs)
            self._last_cmd_in_s = float(v_in_s)
            self._last_cmd_rad_s = float(w_rad_s)

            state_str = None if self.driver.out is None else self.driver.out.get("state")
            self.mission_log.record(
                now_s, enc_d, float(gyro_rad_s), white, changes, tof_list, self.supervisor.received, state_str, pose
            )
            self._outer_ticks += 1

        v_m_s = self._last_cmd_in_s * IN_TO_M
        w_rad_s = self._last_cmd_rad_s
        if self.supervisor.state in ("WAIT_START", "EXCHANGE", "DONE", "STOPPED"):
            v_m_s = 0.0
            w_rad_s = 0.0
        target_rpm = self.runner.shaper.step(v_m_s, w_rad_s, self.tick_dt_s)
        loop_us = self.runner.step(target_rpm, closed_loop=True)
        return {
            "state": self.supervisor.state,
            "laps": self.supervisor.laps,
            "pose": self.estimator.pose(),
            "duty": self.runner.applied,
            "stop_reason": self.runner.safety.stop_reason or self.supervisor.stop_reason,
            "loop_us": loop_us,
        }
