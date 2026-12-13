"""Launch and drive the F Prime flight binary in lockstep."""
from __future__ import annotations

import os
import socket
import struct
import subprocess
import time
from dataclasses import dataclass, field
from pathlib import Path

from fdirsim.bridge import protocol as P
from fdirsim.scenario.schema import REPO_ROOT

FSW_BIN = REPO_ROOT / "fsw" / "build-artifacts" / "Linux" / "Flight" / "bin" / "Flight"
FSW_DICT = REPO_ROOT / "fsw" / "build-artifacts" / "Linux" / "Flight" / "dict" / "FlightTopologyDictionary.json"


@dataclass
class Done:
    tick: int
    actuators: dict[int, bytes] = field(default_factory=dict)
    radio_frames: list[bytes] = field(default_factory=list)
    wdog_strokes: int = 0
    sched: dict | None = None
    egse: list[bytes] = field(default_factory=list)


class FswProcess:
    """One flight computer. `reset()` models an OBC reset: process killed, RAM lost,
    files in `workdir` (the "non-volatile" store: parameter DB, sequences) kept."""

    HANG_S = 1800.0          # wall-clock seconds a live but silent FSW is waited for before the run errors out

    def __init__(self, workdir: Path, binary: Path = FSW_BIN, log_name="fsw.log", fdir: bool = False):
        self.fdir = fdir                 # flight-load option: start with the FDIR supervisor enabled
        self.workdir = Path(workdir).resolve()
        self.workdir.mkdir(parents=True, exist_ok=True)
        self.binary = Path(binary)
        self.sock_path = str(self.workdir / "sim.sock")
        self.log_path = self.workdir / log_name
        self.proc = None
        self.conn = None
        self.task_names: list[str] = []
        self.boots = 0

    # ------------------------------------------------------------------ lifecycle
    def start(self, timeout_s=20.0):
        if not self.binary.exists():
            raise FileNotFoundError(f"{self.binary} missing: build with `make fsw`")
        if os.path.exists(self.sock_path):
            os.unlink(self.sock_path)
        srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        srv.bind(self.sock_path)
        srv.listen(1)
        srv.settimeout(timeout_s)
        log = open(self.log_path, "ab")
        self.proc = subprocess.Popen([str(self.binary), "-s", self.sock_path] + (["-f"] if self.fdir else []), cwd=self.workdir,
                                     stdout=log, stderr=subprocess.STDOUT)
        try:
            self.conn, _ = srv.accept()
        finally:
            srv.close()
        self.conn.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 22)
        self.conn.settimeout(timeout_s)
        ver, self.task_names = P.decode_hello(self._recv())
        if ver != P.PROTOCOL_VERSION:
            raise RuntimeError(f"FSW protocol {ver} != host {P.PROTOCOL_VERSION}")
        self.boots += 1

    def memory_kb(self) -> dict:
        """Peak / current resident memory of the flight process (host-side measurement, Linux only)."""
        try:
            st = Path(f"/proc/{self.proc.pid}/status").read_text().splitlines()
            kv = {l.split(":")[0]: l.split(":")[1].strip() for l in st if ":" in l}
            return {"VmHWM_kB": int(kv["VmHWM"].split()[0]), "VmRSS_kB": int(kv["VmRSS"].split()[0])}
        except Exception:
            return {}

    def close(self):
        if self.proc is not None:
            self.last_memory = self.memory_kb()
        if self.conn is not None:
            try:
                self.conn.sendall(P.encode_shutdown())
            except OSError:
                pass
            self.conn.close()
            self.conn = None
        if self.proc is not None:
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
            self.proc = None

    def kill(self):
        """Hard reset (watchdog bite / power cycle / OBC reset fault)."""
        if self.conn is not None:
            self.conn.close()
            self.conn = None
        if self.proc is not None:
            self.proc.kill()
            self.proc.wait()
            self.proc = None

    @property
    def alive(self) -> bool:
        return self.proc is not None and self.proc.poll() is None and self.conn is not None

    # ------------------------------------------------------------------ io
    def _recv_exact(self, n: int) -> bytes:
        # Lockstep has no real-time deadline: a slow or paused host must never look like an on-board
        # crash (D28). A timeout only means "check the process": a dead process is a crash; a live one
        # is waited for, up to HANG_S of wall time, after which the run errors out (not scored).
        buf = bytearray()
        waited = 0.0
        while len(buf) < n:
            try:
                chunk = self.conn.recv(n - len(buf))
            except socket.timeout:
                if self.proc is None or self.proc.poll() is not None:
                    raise ConnectionError("flight software process died") from None
                waited += self.conn.gettimeout() or 0.0
                if waited >= self.HANG_S:
                    raise RuntimeError(f"flight software unresponsive for {waited:.0f} s wall time") from None
                continue
            if not chunk:
                raise ConnectionError("flight software closed the link")
            buf += chunk
        return bytes(buf)

    def _recv(self) -> bytes:
        (n,) = struct.unpack("<I", self._recv_exact(4))
        return self._recv_exact(n)

    def tick(self, tick: int, obc_ns: int, items: list[tuple[int, P.DeviceFrame]]) -> Done:
        # blocking send: a dead process fails with EPIPE/ECONNRESET, a slow host only delays (D28)
        to = self.conn.gettimeout()
        self.conn.settimeout(None)
        try:
            self.conn.sendall(P.encode_tick(tick, obc_ns, items))
        finally:
            self.conn.settimeout(to)
        t, raw = P.decode_done(self._recv())
        assert t == tick, (t, tick)
        d = Done(tick=t)
        for dev, data in raw:
            if dev == P.Dev.RADIO_TX:
                d.radio_frames.append(data)
            elif dev == P.Dev.WDOG:
                d.wdog_strokes = struct.unpack("<I", data)[0]
            elif dev == P.Dev.SCHED:
                d.sched = P.decode_sched(data)
            elif dev == P.Dev.EGSE:
                d.egse.append(data)
            else:
                d.actuators[dev] = data
        return d


def wall() -> float:
    return time.perf_counter()
