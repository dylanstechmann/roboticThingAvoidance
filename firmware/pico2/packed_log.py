# Log records packed into small blocks of memory, reserved before the robot moves (MicroPython and CPython).
# Free memory on the Pico 2 is not in one piece. Telemetry needs two free pieces of 108 KB while it is built,
# and that failed with 340 KB free on a 32-bit MicroPython with a Pico 2 sized heap.
import gc
import struct

from telemetry import MODES, NAN, SCHEMA_VERSION, STOPS, Telemetry

BLOCK_RECORDS = 64


class PackedRecords:
    """Room for `capacity` records of one struct format, or on the board as many as leave `reserve` bytes free.

    There is always room for one block, so that a log can be written even when memory is short."""

    def __init__(self, record_format, capacity, reserve=0):
        self.record_format = record_format
        self.record_bytes = struct.calcsize(record_format)
        self.capacity = 0
        self.blocks = []
        block_bytes = BLOCK_RECORDS * self.record_bytes
        on_board = hasattr(gc, "mem_free")
        if on_board:
            gc.collect()
        while self.capacity < capacity:
            if self.blocks and on_board and reserve and gc.mem_free() < reserve + block_bytes:
                break
            self.blocks.append(bytearray(block_bytes))
            self.capacity = min(capacity, len(self.blocks) * BLOCK_RECORDS)

    def put(self, n, *values):
        struct.pack_into(self.record_format, self.blocks[n // BLOCK_RECORDS], n % BLOCK_RECORDS * self.record_bytes, *values)

    def get(self, n):
        return struct.unpack_from(self.record_format, self.blocks[n // BLOCK_RECORDS], n % BLOCK_RECORDS * self.record_bytes)


def _number(value):
    return None if value != value else round(value, 4)


class PackedTelemetry(Telemetry):
    """The same ring of schemas/telemetry-v1.json records as Telemetry, without its large arrays."""

    def __init__(self, capacity=3000, reserve=0):
        self.rows = PackedRecords("<ibii9fBBi", capacity, reserve)
        self.capacity = self.rows.capacity
        self.next = 0
        self.size = 0
        self.dropped = 0
        self.seq0 = 0

    def record(self, t_ms, mode, enc, cmd, pwm, rpm, i_a, vbat, estop, stop_reason, loop_us):
        current = (NAN, NAN) if i_a is None else i_a
        self.rows.put(
            self.next, t_ms, MODES.index(mode), enc[0], enc[1], cmd[0], cmd[1], pwm[0], pwm[1], rpm[0], rpm[1],
            current[0], current[1], NAN if vbat is None else vbat, 1 if estop else 0, STOPS.index(stop_reason), loop_us
        )
        self.next = (self.next + 1) % self.capacity
        if self.size == self.capacity:
            self.dropped += 1
            self.seq0 += 1
        else:
            self.size += 1

    def item(self, n):
        r = self.rows.get((self.next - self.size + n) % self.capacity)
        values = [_number(v) for v in r[4:13]]
        return {
            "v": SCHEMA_VERSION, "seq": self.seq0 + n, "t_ms": r[0], "mode": MODES[r[1]], "enc": [r[2], r[3]],
            "cmd": values[0:2], "pwm": values[2:4], "rpm": values[4:6],
            "i_a": None if values[6] is None else values[6:8], "vbat": values[8],
            "estop": bool(r[13]), "stop_reason": STOPS[r[14]], "loop_us": r[15],
        }
