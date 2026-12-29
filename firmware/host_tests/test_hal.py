"""hal.py and main.idle() against stand-ins for MicroPython's `machine` and `time` modules.

This checks pin numbers, signal polarity, and the safe start state in software. It says nothing
about real wiring, which still needs the bench checks.
"""
import sys
import types
import unittest
from unittest import mock

import config
from runner import Runner
from runner_cal import CalibratedRunner


class FakePin:
    IN, OUT, PULL_UP = "in", "out", "pull_up"
    made = {}

    def __init__(self, number, mode=None, pull=None, value=None):
        self.mode, self.pull, self.level = mode, pull, value
        FakePin.made[number] = self

    def value(self, level=None):
        if level is None:
            return self.level
        self.level = level


class FakePwm:
    made = {}

    def __init__(self, pin, freq, duty_u16):
        self.freq, self.duty = freq, duty_u16
        FakePwm.made[next(n for n, p in FakePin.made.items() if p is pin)] = self

    def duty_u16(self, value):
        self.duty = value


class FakeAdc:
    def __init__(self, pin):
        pass

    def read_u16(self):
        return 32768


class FakeEncoder:
    def __init__(self, sm_id, pin_a, pin_b, sign):
        self.args = (sm_id, pin_a, pin_b, sign)

    def poll(self):
        return self.args[0] + 100


class FakeTime:
    """The board's clock. ticks_us() restarts at zero after 2^30 us (18 minutes), and each look at it takes 10 us."""

    def __init__(self, now_us):
        self.now_us = now_us

    def ticks_us(self):
        self.now_us += 10
        return self.now_us % (1 << 30)

    def ticks_ms(self):
        return self.now_us // 1000 % (1 << 30)

    def ticks_diff(self, a, b):
        for ticks in (a, b):
            if not -(1 << 30) <= ticks < 1 << 30:
                raise AssertionError("the board would calculate with the memory address of %d" % ticks)
        return (a - b + (1 << 29)) % (1 << 30) - (1 << 29)


class HalTests(unittest.TestCase):
    def setUp(self):
        FakePin.made, FakePwm.made = {}, {}
        machine = types.SimpleNamespace(ADC=FakeAdc, PWM=FakePwm, Pin=FakePin)
        # patch.dict puts sys.modules back afterwards, so no other test sees these modules.
        modules = mock.patch.dict(sys.modules, {"machine": machine})
        modules.start()
        self.addCleanup(modules.stop)
        for name in ("hal", "main"):
            sys.modules.pop(name, None)
        import hal
        import main

        hal.PioEncoder = FakeEncoder
        self.main = main
        self.hal = hal.PicoHal()

    def pin(self, name):
        return FakePin.made[config.PINS[name]]

    def pwm(self, name):
        return FakePwm.made[config.PINS[name]]

    def test_starts_with_the_driver_disabled_and_zero_duty(self):
        self.assertEqual((self.pin("driver_enable").mode, self.pin("driver_enable").level), (FakePin.OUT, 0))
        for side in ("left", "right"):
            self.assertEqual(self.pwm("pwm_" + side).duty, 0)
            self.assertEqual(self.pwm("pwm_" + side).freq, config.PWM_FREQ_HZ)
            self.assertEqual((self.pin("dir_" + side).mode, self.pin("dir_" + side).level), (FakePin.OUT, 0))

    def test_estop_is_active_when_the_sense_pin_is_high_or_its_wire_is_open(self):
        sense = self.pin("estop_sense")
        self.assertEqual((sense.mode, sense.pull), (FakePin.IN, FakePin.PULL_UP))  # an open wire reads high
        sense.level = 1
        self.assertIs(self.hal.estop_active(), True)
        sense.level = 0
        self.assertIs(self.hal.estop_active(), False)

    def test_fault_and_start_inputs_are_active_low(self):
        for name, reading in (("driver_fault", self.hal.driver_fault), ("start_switch", self.hal.start_pressed)):
            pin = self.pin(name)
            self.assertEqual((pin.mode, pin.pull), (FakePin.IN, FakePin.PULL_UP), name)
            pin.level = 0
            self.assertIs(reading(), True, name)
            pin.level = 1
            self.assertIs(reading(), False, name)

    def test_enable_pin_follows_set_enabled(self):
        self.hal.set_enabled(True)
        self.assertEqual(self.pin("driver_enable").level, 1)
        self.hal.set_enabled(False)
        self.assertEqual(self.pin("driver_enable").level, 0)

    def test_duty_sets_direction_and_size_per_side_and_never_exceeds_full_scale(self):
        # The right motor is mounted mirrored, so forward is the opposite direction there.
        for left, right, left_dir, right_dir, left_duty, right_duty in (
            (0.5, 0.25, 0, 1, 32767, 16383),
            (-0.5, -0.25, 1, 0, 32767, 16383),
            (3.0, -3.0, 0, 0, 65535, 65535),
            (0.0, 0.0, 0, 0, 0, 0),
        ):
            self.hal.set_duty(left, right)
            self.assertEqual((self.pin("dir_left").level, self.pin("dir_right").level), (left_dir, right_dir), (left, right))
            self.assertEqual((self.pwm("pwm_left").duty, self.pwm("pwm_right").duty), (left_duty, right_duty), (left, right))

    def test_encoders_use_their_own_pins_and_signs(self):
        p = config.PINS
        self.assertEqual(self.hal.enc_left.args, (0, p["enc_left_a"], p["enc_left_b"], config.LEFT_ENCODER_SIGN))
        self.assertEqual(self.hal.enc_right.args, (1, p["enc_right_a"], p["enc_right_b"], config.RIGHT_ENCODER_SIGN))
        self.assertEqual(self.hal.poll_encoders(), (100, 101))

    def test_unwired_readings_are_none_and_unchosen_sensors_refuse(self):
        self.assertIsNone(self.hal.battery_v())
        self.assertIsNone(self.hal.currents())
        with mock.patch.object(config, "BATTERY_DIVIDER_RATIO", 4.0):
            self.assertAlmostEqual(self.hal.battery_v(), 6.6, places=3)
        for read in (self.hal.read_gyro, self.hal.read_reflectance, self.hal.read_ranges, self.hal.read_camera):
            self.assertRaises(NotImplementedError, read)

    def test_the_control_loop_keeps_its_pace_when_the_clock_restarts(self):
        import hal

        self.pin("estop_sense").level, self.pin("driver_fault").level = 0, 1
        for loop_class in (Runner, CalibratedRunner):
            with self.subTest(loop=loop_class.__name__), mock.patch.object(hal, "time", FakeTime((1 << 30) - 100000)) as clock:
                loop = loop_class(self.hal, telemetry_capacity=10)
                self.assertTrue(loop.arm())
                deadline = self.hal.ticks_us() + loop.period_us
                starts = []
                for _ in range(40):
                    starts.append(clock.now_us)
                    loop.step((0.2, 0.2), False)
                    deadline = loop.wait_next(deadline)
                self.assertGreater(starts[-1], 1 << 30)
                self.assertLess(max(abs(b - a - 5000) for a, b in zip(starts, starts[1:])), 50)
                clock.now_us = (1 << 31) - 11
                self.assertLess(self.hal.ticks_us() + config.AUTO_STOP_MS * 1000, 1 << 30, "the longest run has to fit")

    def test_boot_leaves_the_motors_off(self):
        # Whatever state the pins were in, idle() ends with zero duty and the driver disabled.
        with mock.patch.object(self.main, "PicoHal", return_value=self.hal):
            self.hal.set_duty(1.0, 1.0)
            self.hal.set_enabled(True)
            self.assertIs(self.main.idle(), self.hal)
        self.assertEqual(self.pin("driver_enable").level, 0)
        self.assertEqual((self.pwm("pwm_left").duty, self.pwm("pwm_right").duty), (0, 0))


if __name__ == "__main__":
    unittest.main()
