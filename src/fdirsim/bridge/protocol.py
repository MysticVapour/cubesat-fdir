"""Host <-> flight-software lockstep wire protocol (Unix stream socket).

Every message: u32 length (LE) then body. Body starts with a u8 type.
  HELLO    (fsw->host) u32 version, u16 n_tasks, n * (u8 len, name)
  TICK     (host->fsw) u64 tick, u64 obc_ns, u16 n_items, items
  DONE     (fsw->host) u64 tick, u16 n_items, items
  SHUTDOWN (host->fsw)
item: u8 dev, u16 len, bytes

The only things that can cross are *device bytes* (sensor frames, radio bytes,
SEU bit-flip events) and FSW outputs (actuator frames, radio frames, watchdog,
scheduler CPU stats). There is no message type that could carry simulator truth.
Must match fsw/Components/SimHub/SimHub.cpp and fsw/Components/Ports/Ports.fpp.
"""
from __future__ import annotations

import struct
from enum import IntEnum

PROTOCOL_VERSION = 1


class Msg(IntEnum):
    HELLO = 0
    TICK = 1
    DONE = 2
    SHUTDOWN = 3


class Dev(IntEnum):
    # sensors / inputs to FSW
    GYRO = 1
    STAR_TRACKER = 2
    CSS = 3
    MAG = 4
    RW_TACH = 5
    EPS = 6
    THERMAL = 7
    RADIO_RX = 8
    RADIO_STATUS = 9
    PAYLOAD = 10
    SEU = 11
    GPS = 12
    # outputs from FSW
    RW_CMD = 32
    MTQ_CMD = 33
    SWITCHES = 34
    RADIO_TX = 35
    WDOG = 36
    SCHED = 0xF0
    EGSE = 0xF1      # test-harness telemetry tap (analysis only)


INPUT_DEVS = {d for d in Dev if d < 32}
OUTPUT_DEVS = {d for d in Dev if d >= 32}


class DeviceFrame(bytes):
    """Raw bytes as a device would put them on the avionics bus.

    The bridge only accepts DeviceFrame instances (see bridge.fsw_process), so code
    that wants to send something to FSW has to go through a device model that
    builds one. Construction is cheap; the type is the point.
    """
    __slots__ = ()


def encode_tick(tick: int, obc_ns: int, items: list[tuple[int, DeviceFrame]]) -> bytes:
    parts = [struct.pack("<BQQH", Msg.TICK, tick, obc_ns, len(items))]
    for dev, data in items:
        if dev not in INPUT_DEVS:
            raise ValueError(f"device {dev} is not an FSW input")
        if not isinstance(data, DeviceFrame):
            raise TypeError("only DeviceFrame payloads may be sent to flight software")
        parts.append(struct.pack("<BH", dev, len(data)))
        parts.append(data)
    body = b"".join(parts)
    return struct.pack("<I", len(body)) + body


def encode_shutdown() -> bytes:
    return struct.pack("<IB", 1, Msg.SHUTDOWN)


def decode_items(b: bytes, off: int, n: int):
    items = []
    for _ in range(n):
        dev, ln = struct.unpack_from("<BH", b, off)
        off += 3
        items.append((dev, b[off:off + ln]))
        off += ln
    return items


def decode_done(body: bytes):
    assert body[0] == Msg.DONE
    tick, n = struct.unpack_from("<QH", body, 1)
    return tick, decode_items(body, 11, n)


def decode_hello(body: bytes):
    assert body[0] == Msg.HELLO
    ver, n = struct.unpack_from("<IH", body, 1)
    off, names = 7, []
    for _ in range(n):
        ln = body[off]
        names.append(body[off + 1:off + 1 + ln].decode())
        off += 1 + ln
    return ver, names


def decode_sched(data: bytes):
    rounds, slices, pending, n = struct.unpack_from("<IIIH", data, 0)
    cpu = struct.unpack_from(f"<{n}Q", data, 14)
    return {"rounds": rounds, "slices": slices, "pending": pending, "task_cpu_ns": cpu}
