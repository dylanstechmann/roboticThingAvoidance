# Logs that fit the Pico 2: the same records in small blocks, the start of a run always kept, and garbage
# collected between control steps. A fake gc module stands in for the board's memory.
import contextlib
import json
import pathlib
import sys
import tempfile
import unittest
from unittest import mock

import bench_e02
import main_v2
import packed_log
import runner
import runner_cal
from host_tests.fakes import FakeHal
from host_tests.test_mission_v2 import _build_synthetic_route_dir, _step_200hz_kinematics
from mission_v2 import RESERVED_BYTES, MissionLogV2, MissionSessionV2
from packed_log import PackedRecords, PackedTelemetry
from runner_cal import CalibratedRunner
from telemetry import Telemetry

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "software"), str(ROOT / "tools" / "bench")]
import fit_motor  # noqa: E402
from stockcar import replay  # noqa: E402


class FakeGc:
    """MicroPython's gc module, for a board with `free` bytes left. A collection moves the clock of `hal` by `takes_us`."""

    def __init__(self, free=1 << 30, hal=None, takes_us=0):
        self.free = free
        self.hal = hal
        self.takes_us = takes_us
        self.collections = 0

    def collect(self):
        self.collections += 1
        if self.hal is not None:
            self.hal.t_us += self.takes_us

    def mem_free(self):
        return self.free


def log_lines(log):
    lines = []
    log.dump(lines.append, json.dumps)
    return [json.loads(line) for line in lines]


def record(log, n=0, **changed):
    values = {"t_s": n * 0.05, "enc_delta": (3, -4), "gyro": 0.25, "white": [False] * 8, "changes": [], "tof": [None] * 4,
              "obs": {"odometry_m": n * 0.01}, "state": "LAP", "pose": (1.0, 2.0, 0.5)}
    values.update(changed)
    log.record(**values)


class PackedTelemetryTests(unittest.TestCase):
    def test_same_records_as_the_sealed_telemetry(self):
        for capacity, count in ((200, 150), (3, 11)):
            old, new = Telemetry(capacity), PackedTelemetry(capacity)
            for n in range(count):
                row = (1000 + 20 * n, ("BENCH", "DRIVE", "IDLE")[n % 3], (n * 7, -n * 5), (0.1 * n, -0.2), (0.33333, -0.5), (12.34567, -n / 3),
                       None if n % 2 else (1.5, 2.25), None if n % 4 else 11.87654, n % 5 == 0, (None, "estop", "auto_stop")[n % 3], 900 + n)
                old.record(*row)
                new.record(*row)
            self.assertEqual((new.size, new.dropped), (old.size, old.dropped))
            self.assertEqual(log_lines(new), log_lines(old))

    def test_a_runner_allocates_its_telemetry_once(self):
        with mock.patch.object(runner, "Telemetry") as sealed:
            log = CalibratedRunner(FakeHal(), telemetry_capacity=3000).log
        self.assertEqual([call.args for call in sealed.call_args_list], [(1,)])
        self.assertIsInstance(log, PackedTelemetry)
        self.assertEqual(log.capacity, 3000)


@contextlib.contextmanager
def board_memory(free):
    """Makes packed_log allocate from a board with `free` bytes. Gives its gc module and the sizes allocated."""
    board, sizes = FakeGc(free), []

    def allocate(size):
        board.free -= size
        sizes.append(size)
        return bytearray(size)

    with mock.patch.object(packed_log, "gc", board), mock.patch.object(packed_log, "bytearray", allocate, create=True):
        yield board, sizes


class PackedRecordsTests(unittest.TestCase):
    def test_leaves_the_reserved_memory_free(self):
        with board_memory(10_000) as (board, sizes):
            records = PackedRecords("<i", 5000, reserve=8000)
        self.assertEqual(board.collections, 1, "garbage must not count as used memory")
        self.assertEqual(records.capacity, 7 * packed_log.BLOCK_RECORDS)
        self.assertEqual(set(sizes), {256}, "one large piece may not exist")
        self.assertGreaterEqual(board.free, 8000)

    def test_has_room_for_one_block_when_memory_is_short(self):
        with board_memory(1000):
            log = PackedTelemetry(3000, reserve=8000)
        for n in range(100):
            log.record(n, "DRIVE", (0, 0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0), None, None, False, None, 0)
        self.assertEqual((log.size, log.dropped), (64, 36))
        self.assertEqual([r["t_ms"] for r in log_lines(log)], list(range(36, 100)))

    def test_holds_exactly_the_capacity(self):
        with mock.patch.object(packed_log, "gc", FakeGc(free=0)):
            records = PackedRecords("<i", 100)  # without a reserve: all of it, or MicroPython raises MemoryError
        for n in range(100):
            records.put(n, -n)
        self.assertEqual([records.get(n)[0] for n in range(100)], [-n for n in range(100)])
        self.assertEqual(records.capacity, 100)


class MissionLogTests(unittest.TestCase):
    def test_a_record_comes_back_as_it_was(self):
        log = MissionLogV2((8.6, 31.5, 0.0))
        white = [True, False, False, False, False, False, False, True]
        record(log, t_s=12.345, enc_delta=(141, -97), gyro=-0.12345, white=white, changes=[0, 7], tof=[20.126, 118.5, 0.5, 7.0],
               obs={"start_signal": True, "apriltag_box": 2, "odometry_m": 3.14159}, state="TO_PIT", pose=(36.51234, 24.00006, -3.14159))
        record(log, pose=None, state=None, obs={}, tof=[None, float("inf"), 0.0, float("nan")])
        first, second = log_lines(log)[1:]
        self.assertEqual(first, {
            "v": 1, "seq": 0, "t_s": 12.345, "enc": [141, -97], "gyro": -0.12345, "white": white, "changes": [0, 7],
            "tof": [20.126, 118.5, 0.5, 7.0], "obs": {"start_signal": True, "apriltag_box": 2, "odometry_m": 3.1416},
            "state": "TO_PIT", "pose": [36.5123, 24.0001, -3.14159]})
        self.assertEqual((second["seq"], second["pose"], second["state"], second["obs"]), (1, None, None, {}))
        self.assertEqual(second["tof"], [None, None, 0.0, None])

    def test_short_or_long_sensor_lists_do_not_stop_the_robot(self):
        log = MissionLogV2((0.0, 0.0, 0.0))
        record(log, white=[True] * 3, tof=[5.0], enc_delta=(-10 ** 6, 10 ** 6))
        record(log, white=[True] * 10, changes=[9], tof=[5.0] * 6, enc_delta=(10 ** 6, -10 ** 6))
        short, long = log_lines(log)[1:]
        self.assertEqual((short["white"], short["tof"], short["enc"]), ([True] * 3 + [False] * 5, [5.0, None, None, None], [-32768, 32767]))
        self.assertEqual((long["white"], long["changes"], long["tof"], long["enc"]), ([True] * 8, [], [5.0] * 4, [32767, -32768]))

    def test_a_full_log_keeps_the_start_and_counts_the_rest(self):
        log = MissionLogV2((0.0, 0.0, 0.0), capacity=100)
        for n in range(130):
            record(log, n)
        self.assertEqual([r["seq"] for r in log_lines(log)[1:]], list(range(100)))
        self.assertEqual(log.dropped, 30)

    def test_room_for_a_whole_match_in_143_kb(self):
        log = MissionLogV2((0.0, 0.0, 0.0), dt_s=0.05, stop_at_s=178.0)
        self.assertGreaterEqual(log.rows.capacity, 178 * 20)
        self.assertLess(sum(len(block) for block in log.rows.blocks), 144 * 1024)

    def test_the_whole_match_fits_and_telemetry_gets_the_rest(self):
        for free in (340_000, 300_000):  # about what a Pico 2 and a Pico 2 W have left at this point
            with tempfile.TemporaryDirectory(prefix="packed_log_") as tmp, board_memory(free) as (board, _sizes):
                _build_synthetic_route_dir(pathlib.Path(tmp))
                session = MissionSessionV2(FakeHal(), tmp)
            self.assertEqual(session.mission_log.rows.capacity, 178 * 20 + 1)
            self.assertGreaterEqual(session.runner.log.capacity, 50 * 15, "at least 15 s")
            self.assertGreaterEqual(board.free, RESERVED_BYTES)

    def test_observations_are_stored_once_and_cannot_fill_the_memory(self):
        log = MissionLogV2((0.0, 0.0, 0.0))
        for n in range(1000):
            record(log, n, obs={"start_signal": n % 2 == 0, "odometry_m": n * 0.01})
        self.assertEqual(len(log._observations), 3)
        self.assertEqual(log_lines(log)[8]["obs"], {"start_signal": False, "odometry_m": 0.07})
        for n in range(1000):
            record(log, n, obs={"changes_every_tick": n})
        kept = log.size
        record(log, obs={})
        self.assertEqual(log.size, kept, "a record after a dropped one would hide the gap")
        self.assertEqual((len(log._observations), log.size + log.dropped), (255, 2001))


class RunnerTimingTests(unittest.TestCase):
    def collected_after(self, loop, hal, step, steps):
        """How many steps were done at each collection."""
        board, done = FakeGc(), []
        with mock.patch.object(runner_cal, "gc", board):
            self.assertTrue(loop.arm())
            deadline = hal.ticks_us() + loop.period_us
            for n in range(1, steps + 1):
                step()
                self.assertEqual(board.collections, len(done), "never inside a step")
                deadline = loop.wait_next(deadline)
                done += [n] * (board.collections - len(done))
        return done

    def test_bench_and_floor_runs_collect_right_after_a_logged_step(self):
        hal = FakeHal(step_us=10)
        loop = CalibratedRunner(hal, mode="DRIVE", telemetry_capacity=10)
        done = self.collected_after(loop, hal, lambda: loop.drive(0.1, 0.0), 350)
        self.assertEqual(done, [1, 101, 201, 301])
        self.assertEqual([(n - 1) % loop.log_every_n_ticks for n in done], [0] * 4)

    def test_missions_collect_halfway_between_estimator_updates(self):
        hal = FakeHal(step_us=10)
        with tempfile.TemporaryDirectory(prefix="packed_log_") as tmp:
            _build_synthetic_route_dir(pathlib.Path(tmp))
            session = MissionSessionV2(hal, tmp, mission_log_capacity=10)
            self.assertEqual(self.collected_after(session.runner, hal, session.step_tick, 40), [5, 15, 25, 35])

    def test_slow_collections_do_not_change_the_motor_calibration(self):
        # After a collection of 9 ms the next step starts late and the one after it lasts 1 ms instead of 5.
        fits = []
        for takes_us in (0, 9000, 14000):
            hal = FakeHal(step_us=10)
            with mock.patch.object(runner_cal, "gc", FakeGc(hal=hal, takes_us=takes_us)):
                loop = CalibratedRunner(hal, telemetry_capacity=2000)
                self.assertEqual(bench_e02.run(loop, "both", steps=(0.4, 0.7, 1.0), hold_ms=2000, settle_ms=500), "completed")
            self.assertAlmostEqual(loop.worst_late_us, max(0, takes_us - 5000), delta=50)
            fits.append(fit_motor.fit(log_lines(loop.log), "left"))
        for fit in fits:
            self.assertAlmostEqual(fit["k_rpm_per_duty"], 150 / 0.95, delta=1.0)
            self.assertAlmostEqual(fit["deadband_duty"], 0.05, delta=0.005)

    def test_reports_how_late_the_loop_ran(self):
        hal = FakeHal(step_us=10)
        loop = CalibratedRunner(hal, telemetry_capacity=10)
        loop.wait_next(hal.t_us + 500)
        self.assertEqual(loop.worst_late_us, 0)
        loop.wait_next(hal.t_us - 7000)
        self.assertEqual(loop.worst_late_us, 7010)
        with tempfile.TemporaryDirectory(prefix="packed_log_") as tmp:
            _build_synthetic_route_dir(pathlib.Path(tmp))
            for command in (
                lambda hal: main_v2.bench(steps=(0.5,), hold_ms=100, settle_ms=50, hal=hal, out_dir=tmp),
                lambda hal: main_v2.floor(length_m=0.1, hal=hal, out_dir=tmp),
                lambda hal: main_v2.mission(routes_dir=tmp, max_steps=30, require_preflight=False, hal=hal, out_dir=tmp),
            ):
                hal = FakeHal(step_us=10)
                with mock.patch.object(runner_cal, "gc", FakeGc(hal=hal, takes_us=14000)):
                    self.assertEqual(command(hal)["worst_late_ms"], 9)


class MissionLogReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory(prefix="packed_log_") as tmp:
            routes = pathlib.Path(tmp)
            _build_synthetic_route_dir(routes)
            hal = FakeHal(step_us=10)
            session = MissionSessionV2(hal, str(routes), start_pose=(8.6, 31.5, 0.0), default_box=2)
            session.supervisor.lap_length_m = 2.0
            session.arm()
            cls.end = _step_200hz_kinematics(hal, session, lambda tick, _s: {"start_signal": tick >= 10, "apriltag_box": 2}, max_ticks=26000)
        cls.header, *cls.records = log_lines(session.mission_log)

    def test_a_mission_over_a_minute_replays_from_its_start(self):
        self.assertEqual((self.end["state"], self.end["laps"]), ("DONE", 3))
        self.assertGreater(len(self.records), 1200, "longer than the old log could hold")
        self.assertEqual(replay.validate(self.header, self.records), [])
        report = replay.compare(self.records, replay.replay(self.header, self.records))
        self.assertLess(report["largest_pose_difference"], 0.01)

    def test_the_log_holds_what_the_supervisor_received(self):
        crossings = [r["state"] for r in self.records if r["obs"].get("checker_crossing")]
        self.assertEqual(crossings, ["LAP", "LAP", "TO_PIT", "LAP", "PARK"])
        self.assertTrue(self.records[-1]["obs"]["in_assigned_box"])
        self.assertAlmostEqual(self.records[-1]["obs"]["odometry_m"], 11.16, delta=0.3)


class MissionReportTests(unittest.TestCase):
    def test_a_full_flash_does_not_lose_the_report_or_the_other_log(self):
        def full_after_mission_log(path, mode="r"):
            if path.endswith("telemetry.jsonl"):
                raise OSError(28, "No space left on device")
            return open(path, mode)

        with tempfile.TemporaryDirectory(prefix="packed_log_") as tmp:
            routes = pathlib.Path(tmp)
            _build_synthetic_route_dir(routes)
            hal = FakeHal(step_us=10)
            with mock.patch.object(main_v2, "open", full_after_mission_log, create=True):
                report = main_v2.mission(routes_dir=str(routes), hal=hal, out_dir=tmp, max_steps=60, require_preflight=False)
            self.assertEqual(len(pathlib.Path(report["mission_log_path"]).read_text().splitlines()), report["mission_log_records"])
        self.assertTrue(report["ok"])
        self.assertEqual((report["mission_log_records"], report["mission_log_dropped"], report["telemetry_records"]), (7, 0, 0))
        self.assertEqual(len(report["log_errors"]), 1)
        self.assertIn("telemetry.jsonl is incomplete", report["log_errors"][0])
        self.assertFalse(hal.enabled)


if __name__ == "__main__":
    unittest.main()
