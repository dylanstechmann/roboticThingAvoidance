# Additive calibrated runner for Pico 2 (RP2350) MicroPython & CPython host parity.
#
# Extends firmware/pico2/runner.py without mutating any sealed legacy firmware file:
# - Loads asymmetric per-side motor calibration (LEFT/RIGHT_K_RPM_PER_DUTY,
#   LEFT/RIGHT_DEADBAND_DUTY) from a config_sim_export.py module or motor-calibration/v1 dict.
# - Parameterizes DriveShaper, SafetyMonitor, and WheelSpeedController from the supplied
#   config module while keeping all Runner safety latches and telemetry-v1 logging intact.
#
# Not flashed or validated on physical hardware; synthetic host/simulator parity only.
import gc
import math

import config
from drive import DriveShaper
from motor import WheelSpeedController, rpm_from_counts
from packed_log import PackedTelemetry
from runner import Runner
from safety import SafetyMonitor, clamp

K_RPM_MIN = 10.0
K_RPM_MAX = 5000.0
DEADBAND_MIN = -0.5
DEADBAND_MAX = 0.95
STATIC_DUTY_MAX = 0.9
# One garbage collection takes about 9 ms on an RP2350 with 256 KB of live buffers (measured in CircuitPython
# pull request 11708), and a control tick is 5 ms. Inside step() it counts as an overrun, and 21 of those stop
# the robot, so collect between steps, before the memory runs out and MicroPython does it at a random place.
# The step after a collection starts late and the next two catch up, so their speed readings are wrong. Bench and
# floor logs calibrate the motors, so here it follows a logged step and is over before the next one.
COLLECT_EVERY = 100  # steps; a floor trial makes about 130 KB of garbage in that time
COLLECT_AFTER = 1


def _is_finite_num(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    return not math.isnan(value) and not math.isinf(value)


def _validate_k_rpm(value, label):
    if not _is_finite_num(value):
        raise ValueError(label + " must be a finite number")
    k = float(value)
    if k < K_RPM_MIN or k > K_RPM_MAX:
        raise ValueError(label + " out of plausible range [10, 5000]")
    return k


def _validate_deadband(value, label):
    if not _is_finite_num(value):
        raise ValueError(label + " must be a finite number")
    db = float(value)
    if db < DEADBAND_MIN or db >= DEADBAND_MAX:
        raise ValueError(label + " out of plausible range [-0.5, 0.95)")
    return clamp(db, 0.0, STATIC_DUTY_MAX)


def _validate_opt_tau(value, label):
    if value is None:
        return None
    if not _is_finite_num(value):
        raise ValueError(label + " must be finite or None")
    tau = float(value)
    if tau < 0.0 or tau > 5.0:
        raise ValueError(label + " out of plausible range [0, 5]")
    return tau


def _apply_side_record(state, rec, side_override=None):
    if not isinstance(rec, dict):
        raise ValueError("motor calibration side record must be a dict")
    side = side_override if side_override is not None else rec.get("side")
    if side is not None:
        side = str(side).strip().lower()
        if side not in ("left", "right"):
            raise ValueError("unknown calibration side: " + side)
    if "k_rpm_per_duty" not in rec or rec["k_rpm_per_duty"] is None:
        raise ValueError("motor-calibration/v1 record missing k_rpm_per_duty")
    k_val = _validate_k_rpm(rec["k_rpm_per_duty"], "k_rpm_per_duty")
    db_val = None
    if "deadband_duty" in rec and rec["deadband_duty"] is not None:
        db_val = _validate_deadband(rec["deadband_duty"], "deadband_duty")
    tau_val = None
    has_tau = "tau_s" in rec and rec["tau_s"] is not None
    if has_tau:
        tau_val = _validate_opt_tau(rec["tau_s"], "tau_s")

    sides = ("left", "right") if side is None else (side,)
    for s in sides:
        suffix = "_l" if s == "left" else "_r"
        state["k_rpm_per_duty" + suffix] = k_val
        if db_val is not None:
            state["deadband_duty" + suffix] = db_val
        if has_tau:
            state["tau_s" + suffix] = tau_val
    state["calibrated"] = True


def load_motor_calibration(cfg=None, motor_cal=None):
    """Resolve per-side motor feed-forward calibration matching HardwareBridge & MissionController."""
    cfg_mod = config if cfg is None else cfg
    max_rpm = _validate_k_rpm(getattr(cfg_mod, "MAX_OUTPUT_RPM", config.MAX_OUTPUT_RPM), "MAX_OUTPUT_RPM")
    state = {
        "calibrated": False,
        "k_rpm_per_duty_l": max_rpm,
        "k_rpm_per_duty_r": max_rpm,
        "deadband_duty_l": 0.0,
        "deadband_duty_r": 0.0,
        "tau_s_l": _validate_opt_tau(getattr(cfg_mod, "LEFT_TAU_S", None), "LEFT_TAU_S"),
        "tau_s_r": _validate_opt_tau(getattr(cfg_mod, "RIGHT_TAU_S", None), "RIGHT_TAU_S"),
    }

    for attr, key in (("LEFT_K_RPM_PER_DUTY", "k_rpm_per_duty_l"), ("RIGHT_K_RPM_PER_DUTY", "k_rpm_per_duty_r")):
        raw = getattr(cfg_mod, attr, None)
        if raw is not None:
            if not _is_finite_num(raw):
                raise ValueError(attr + " must be finite")
            if float(raw) != 0.0:
                state[key] = _validate_k_rpm(raw, attr)
                state["calibrated"] = True

    for attr, key in (("LEFT_DEADBAND_DUTY", "deadband_duty_l"), ("RIGHT_DEADBAND_DUTY", "deadband_duty_r")):
        raw = getattr(cfg_mod, attr, None)
        if raw is not None:
            state[key] = _validate_deadband(raw, attr)
            if state[key] > 0.0:
                state["calibrated"] = True

    if motor_cal is None:
        return state

    if isinstance(motor_cal, (list, tuple)):
        if len(motor_cal) == 0:
            raise ValueError("motor_cal list must not be empty")
        for entry in motor_cal:
            _apply_side_record(state, entry)
        return state

    if not isinstance(motor_cal, dict):
        raise ValueError("motor_cal must be a dict, list, or None")

    src = motor_cal
    if isinstance(src.get("motor_calibration"), dict):
        src = src["motor_calibration"]
    if isinstance(src.get("sides"), dict):
        sides_map = src["sides"]
        if "left" in sides_map and sides_map["left"] is not None:
            _apply_side_record(state, sides_map["left"], side_override="left")
        if "right" in sides_map and sides_map["right"] is not None:
            _apply_side_record(state, sides_map["right"], side_override="right")
        return state

    if "left" in src or "right" in src:
        if "left" in src and src["left"] is not None:
            _apply_side_record(state, src["left"], side_override="left")
        if "right" in src and src["right"] is not None:
            _apply_side_record(state, src["right"], side_override="right")
        return state

    if "k_rpm_per_duty" in src:
        _apply_side_record(state, src)
        return state

    handled_flat = False
    for flat_k, state_k in (("k_rpm_per_duty_l", "k_rpm_per_duty_l"), ("k_rpm_per_duty_r", "k_rpm_per_duty_r")):
        if flat_k in src and src[flat_k] is not None:
            if not _is_finite_num(src[flat_k]):
                raise ValueError(flat_k + " must be finite")
            if float(src[flat_k]) != 0.0:
                state[state_k] = _validate_k_rpm(src[flat_k], flat_k)
                state["calibrated"] = True
            handled_flat = True
    for flat_db, state_db in (("deadband_duty_l", "deadband_duty_l"), ("deadband_duty_r", "deadband_duty_r")):
        if flat_db in src and src[flat_db] is not None:
            state[state_db] = _validate_deadband(src[flat_db], flat_db)
            if state[state_db] > 0.0:
                state["calibrated"] = True
            handled_flat = True
    for flat_tau, state_tau in (("tau_s_l", "tau_s_l"), ("tau_s_r", "tau_s_r")):
        if flat_tau in src and src[flat_tau] is not None:
            state[state_tau] = _validate_opt_tau(src[flat_tau], flat_tau)
            handled_flat = True
    if not handled_flat and len(src) > 0:
        raise ValueError("unrecognized motor_cal payload keys")
    return state


class CalibratedRunner(Runner):
    """Fixed-rate control loop supporting exported config_sim_export.py & asymmetric L/R motor cal."""

    def __init__(
        self,
        hal,
        mode="BENCH",
        telemetry_capacity=3000,
        cfg=None,
        motor_cal=None,
        kp=0.004,
        ki=0.03,
        max_slew_per_s=4.0,
        quantize_pwm_16bit=False,
        collect_every=COLLECT_EVERY,
        collect_after=COLLECT_AFTER,
    ):
        super().__init__(hal, mode=mode, telemetry_capacity=1)  # its telemetry is replaced on the next line
        self.log = PackedTelemetry(telemetry_capacity)
        self.cfg = config if cfg is None else cfg
        self.calibration = load_motor_calibration(self.cfg, motor_cal)
        self.quantize_pwm_16bit = bool(quantize_pwm_16bit)

        auto_stop_ms = int(getattr(self.cfg, "AUTO_STOP_MS", config.AUTO_STOP_MS))
        cmd_timeout_ms = int(getattr(self.cfg, "COMMAND_TIMEOUT_MS", config.COMMAND_TIMEOUT_MS))
        control_hz = int(getattr(self.cfg, "CONTROL_HZ", config.CONTROL_HZ))
        self.counts_per_rev = int(getattr(self.cfg, "COUNTS_PER_OUTPUT_REV", config.COUNTS_PER_OUTPUT_REV))
        self.log_every_n_ticks = int(getattr(self.cfg, "LOG_EVERY_N_TICKS", config.LOG_EVERY_N_TICKS))
        self.period_us = 1000000 // control_hz

        self.safety = SafetyMonitor(auto_stop_ms, cmd_timeout_ms)

        k_l = self.calibration["k_rpm_per_duty_l"]
        k_r = self.calibration["k_rpm_per_duty_r"]
        db_l = self.calibration["deadband_duty_l"]
        db_r = self.calibration["deadband_duty_r"]
        self.left = WheelSpeedController(
            kp=kp,
            ki=ki,
            kff=1.0 / k_l,
            static_duty=db_l,
            max_slew_per_s=max_slew_per_s,
            max_rpm=k_l,
        )
        self.right = WheelSpeedController(
            kp=kp,
            ki=ki,
            kff=1.0 / k_r,
            static_duty=db_r,
            max_slew_per_s=max_slew_per_s,
            max_rpm=k_r,
        )
        self.shaper = DriveShaper(
            float(getattr(self.cfg, "MAX_WHEEL_RPM", config.MAX_WHEEL_RPM)),
            float(getattr(self.cfg, "MAX_ACCEL_M_S2", config.MAX_ACCEL_M_S2)),
            float(getattr(self.cfg, "MAX_BRAKE_M_S2", config.MAX_BRAKE_M_S2)),
            float(getattr(self.cfg, "MAX_YAW_ACCEL_RAD_S2", config.MAX_YAW_ACCEL_RAD_S2)),
            float(getattr(self.cfg, "WHEEL_RADIUS_M", config.WHEEL_RADIUS_M)),
            float(getattr(self.cfg, "HALF_TRACK_M", config.HALF_TRACK_M)),
        )
        self.collect_every = collect_every
        self.collect_after = collect_after
        self.worst_late_us = 0

    def wait_next(self, deadline_us):
        if self.tick % self.collect_every == self.collect_after and hasattr(gc, "mem_free"):
            gc.collect()
        late_us = self.hal.ticks_diff(self.hal.ticks_us(), deadline_us)
        if late_us > self.worst_late_us:
            self.worst_late_us = late_us
        return super().wait_next(deadline_us)

    def _quantize_duty(self, duty):
        if not self.quantize_pwm_16bit:
            return duty
        return (round(duty[0] * 65535.0) / 65535.0, round(duty[1] * 65535.0) / 65535.0)

    def step(self, command, closed_loop):
        start = self.hal.ticks_us()
        now = self.hal.ticks_ms()
        counts = self.hal.poll_encoders()
        dt_s = self.period_us / 1000000
        self.rpm = (
            rpm_from_counts(counts[0] - self.last_counts[0], dt_s, self.counts_per_rev),
            rpm_from_counts(counts[1] - self.last_counts[1], dt_s, self.counts_per_rev),
        )
        self.last_counts = counts
        self.safety.note_command(now)
        self.safety.update(now, self.hal.estop_active(), self.hal.driver_fault())
        if closed_loop:
            duty = (
                self.left.step(command[0], self.rpm[0], dt_s),
                self.right.step(command[1], self.rpm[1], dt_s),
            )
        else:
            duty = command
        filtered = self.safety.filter(duty[0], duty[1])
        self.applied = self._quantize_duty(filtered)
        self.hal.set_duty(self.applied[0], self.applied[1])
        if self.safety.stopped:
            self.hal.set_enabled(False)
            self.left.reset()
            self.right.reset()
            self.shaper.reset()
        loop_us = self.hal.ticks_diff(self.hal.ticks_us(), start)
        if loop_us > self.period_us:
            self.safety.note_overrun()
        if self.tick % self.log_every_n_ticks == 0:
            self.log.record(
                now,
                self.mode,
                counts,
                command,
                self.applied,
                self.rpm,
                self.hal.currents(),
                self.hal.battery_v(),
                self.hal.estop_active(),
                self.safety.stop_reason,
                loop_us,
            )
        self.tick += 1
        return loop_us
