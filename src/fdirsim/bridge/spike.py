"""M0.2 spike: deterministic, sim-driven F Prime.

Runs the flight binary for N ticks with only a radio-modem status device,
hashes every downlinked transfer frame, and reports lockstep overhead.
Usage: python -m fdirsim.bridge.spike [ticks]
"""
from __future__ import annotations

import binascii
import hashlib
import json
import struct
import sys
import tempfile
from pathlib import Path

from fdirsim.bridge import protocol as P
from fdirsim.bridge.fsw_process import FswProcess, wall


def radio_status(free_slots: int, tx_on=1, lock=1, rate_bps=1_000_000) -> P.DeviceFrame:
    return P.DeviceFrame(struct.pack("<HBBI", free_slots, tx_on, lock, rate_bps))


def run(ticks: int, workdir: Path, free_slots=8):
    fsw = FswProcess(workdir)
    fsw.start()
    h = hashlib.sha256()
    n_frames = crc_bad = 0
    cpu_ns = 0
    t0 = wall()
    for k in range(ticks):
        d = fsw.tick(k, k * 100_000_000, [(P.Dev.RADIO_STATUS, radio_status(free_slots))])
        for f in d.radio_frames:
            h.update(f)
            n_frames += 1
            # CCSDS TM frame: FECF = CRC-16-CCITT (init 0xFFFF) over all preceding bytes
            if binascii.crc_hqx(f[:-2], 0xFFFF) != struct.unpack(">H", f[-2:])[0]:
                crc_bad += 1
        if d.sched:
            cpu_ns += sum(d.sched["task_cpu_ns"])
    dt = wall() - t0
    fsw.close()
    return {"ticks": ticks, "frames": n_frames, "frame_len": None, "crc_bad": crc_bad,
            "sha256": h.hexdigest(), "wall_s": dt, "us_per_tick": dt / ticks * 1e6,
            "realtime_factor": ticks * 0.1 / dt, "fsw_task_cpu_ms": cpu_ns / 1e6,
            "tasks": fsw.task_names}


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 6000
    with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
        r1, r2 = run(n, Path(a)), run(n, Path(b))
    print(json.dumps({"run1": r1, "run2_sha256": r2["sha256"], "identical": r1["sha256"] == r2["sha256"]}, indent=1))
