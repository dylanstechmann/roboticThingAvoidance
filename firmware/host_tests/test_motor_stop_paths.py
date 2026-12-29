# Every way the control loop stops the motors, for both loops: Runner (used by main.py) and CalibratedRunner
# (used by main_v2.py). Each has its own copy of the step, so each needs these tests.
import json
import unittest

import config
from host_tests.fakes import FakeHal
from motor import WheelSpeedController
from runner import Runner
from runner_cal import CalibratedRunner

LOOPS = (Runner, CalibratedRunner)
TARGET_RPM = (100.0, 100.0)


def armed(loop_class, step_us=10):
    hal = FakeHal(step_us=step_us)
    loop = loop_class(hal, mode="DRIVE", telemetry_capacity=200)
    if not loop.arm():
        raise AssertionError("the loop did not arm")
    return loop, hal


def run(loop, hal, steps, command=TARGET_RPM):
    for _ in range(steps):
        loop.step(command, True)
        hal.t_us += loop.period_us


class StopPathTests(unittest.TestCase):
    def test_stop_turns_the_motors_off(self):
        for loop_class in LOOPS:
            with self.subTest(loop=loop_class.__name__):
                loop, hal = armed(loop_class)
                run(loop, hal, 100)
                self.assertGreater(min(hal.duty), 0.3)
                self.assertTrue(hal.enabled)
                loop.stop()
                self.assertEqual((hal.duty, hal.enabled), ((0.0, 0.0), False))
                self.assertEqual(loop.safety.stop_reason, "command_watchdog")
                run(loop, hal, 3)
                self.assertEqual((hal.duty, hal.enabled), ((0.0, 0.0), False), "a command after stop() must not move the robot")

    def test_stop_keeps_the_first_reason(self):
        for loop_class in LOOPS:
            with self.subTest(loop=loop_class.__name__):
                loop, hal = armed(loop_class)
                hal.estop = True
                run(loop, hal, 1)
                loop.stop()
                self.assertEqual(loop.safety.stop_reason, "estop")

    def test_too_many_slow_steps_stop_the_motors(self):
        # The fake clock moves by step_us between the start and the end of a step. A step may take 5000 us.
        for loop_class in LOOPS:
            with self.subTest(loop=loop_class.__name__):
                loop, hal = armed(loop_class, step_us=5000)
                run(loop, hal, 40)
                self.assertFalse(loop.safety.stopped, "a step that just fits is not slow")
                loop, hal = armed(loop_class, step_us=5001)
                run(loop, hal, 20)
                self.assertFalse(loop.safety.stopped)
                run(loop, hal, 2)
                self.assertEqual(loop.safety.stop_reason, "loop_overrun")
                self.assertEqual((hal.duty, hal.enabled), ((0.0, 0.0), False))

    def test_a_restart_after_a_stop_begins_from_zero(self):
        for loop_class in LOOPS:
            with self.subTest(loop=loop_class.__name__):
                loop, hal = armed(loop_class)
                for _ in range(400):
                    loop.drive(0.3, 0.5)
                    hal.t_us += loop.period_us
                self.assertGreater(min(hal.duty), 0.3)
                hal.estop = True
                run(loop, hal, 1)
                self.assertEqual((loop.left.integral, loop.right.integral), (0.0, 0.0))
                hal.estop = False
                self.assertTrue(loop.arm())
                loop.drive(0.3, 0.5)
                one_step_s = loop.period_us / 1e6
                self.assertLessEqual(max(abs(d) for d in hal.duty), loop.left.max_slew_per_s * one_step_s + 1e-4)
                self.assertLessEqual(loop.shaper.speed, config.MAX_ACCEL_M_S2 * one_step_s + 1e-9)
                self.assertLessEqual(loop.shaper.yaw_rate, config.MAX_YAW_ACCEL_RAD_S2 * one_step_s + 1e-9)

    def test_speed_is_measured_from_the_moment_of_arming(self):
        # Wheels turned by hand before arming must not look like speed in the first step.
        for loop_class in LOOPS:
            with self.subTest(loop=loop_class.__name__):
                hal = FakeHal(step_us=10)
                hal.left.position_rev = hal.right.position_rev = 3.0
                loop = loop_class(hal, telemetry_capacity=10)
                loop.arm()
                loop.step((0.0, 0.0), False)
                self.assertEqual(loop.rpm, (0.0, 0.0))

    def test_every_fourth_step_is_logged(self):
        for loop_class in LOOPS:
            with self.subTest(loop=loop_class.__name__):
                loop, hal = armed(loop_class)
                run(loop, hal, 3 * config.LOG_EVERY_N_TICKS + 1)
                lines = []
                loop.log.dump(lines.append, json.dumps)
                times = [json.loads(line)["t_ms"] for line in lines]
                self.assertEqual([b - a for a, b in zip(times, times[1:])], [5 * config.LOG_EVERY_N_TICKS] * 3)


class AntiWindupTests(unittest.TestCase):
    """At full duty the integral may shrink but not grow, in both directions."""

    def test_no_growth_at_full_duty(self):
        for sign in (1, -1):
            loop = WheelSpeedController()
            for _ in range(200):
                loop.step(sign * 150.0, 0.0, 0.005)
            self.assertEqual((loop.integral, loop.output), (0.0, sign * 1.0))

    def test_shrinks_when_the_wheel_is_too_fast(self):
        for sign in (1, -1):
            loop = WheelSpeedController()
            loop.integral = sign * 0.8
            loop.step(sign * 150.0, sign * 160.0, 0.005)
            self.assertAlmostEqual(loop.integral, sign * (0.8 - 0.03 * 10 * 0.005))


if __name__ == "__main__":
    unittest.main()
