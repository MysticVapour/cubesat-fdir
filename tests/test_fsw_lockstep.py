"""Flight software in the loop: determinism and radio flow control (run inside Docker)."""
import pytest

from fdirsim.bridge import spike

pytestmark = pytest.mark.fsw


def test_bit_identical_downlink(tmp_path):
    a = spike.run(1200, tmp_path / "a")
    b = spike.run(1200, tmp_path / "b")
    assert a["frames"] > 50
    assert a["crc_bad"] == 0
    assert a["sha256"] == b["sha256"]


def test_modem_backpressure_limits_frames(tmp_path):
    """With 1 free modem slot per tick the FSW may hand over at most ~1 frame per tick."""
    r = spike.run(600, tmp_path / "c", free_slots=1)
    assert r["frames"] <= 600 + 1
    r0 = spike.run(600, tmp_path / "d", free_slots=0)
    # only the priming frame can leave when the modem never has room
    assert r0["frames"] <= 1


def test_lockstep_overhead_reasonable(tmp_path):
    r = spike.run(3000, tmp_path / "e")
    assert r["us_per_tick"] < 2000, r["us_per_tick"]


def test_paused_host_is_not_an_obc_crash(tmp_path):
    """A stalled FSW process (host load, laptop sleep) is waited for; only a dead one is a crash (D28)."""
    import os
    import signal
    import threading

    from fdirsim.bridge import protocol as P
    from fdirsim.bridge.fsw_process import FswProcess
    fsw = FswProcess(tmp_path / "p")
    fsw.start(timeout_s=0.5)
    try:
        st = [(P.Dev.RADIO_STATUS, spike.radio_status(8))]
        for k in range(1, 20):
            fsw.tick(k, k * 100_000_000, st)
        os.kill(fsw.proc.pid, signal.SIGSTOP)                       # stall for 4x the socket timeout
        threading.Timer(2.0, os.kill, (fsw.proc.pid, signal.SIGCONT)).start()
        d = fsw.tick(20, 20 * 100_000_000, st)
        assert d.tick == 20
        fsw.proc.kill()
        fsw.proc.wait()
        with pytest.raises((ConnectionError, OSError)):
            fsw.tick(21, 21 * 100_000_000, st)
    finally:
        fsw.kill()
