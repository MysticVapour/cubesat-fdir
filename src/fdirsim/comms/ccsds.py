"""CCSDS framing on the ground side: TM transfer frames (132.0-B), TC transfer
frames (232.0-B) and Space Packets (133.0-B), matching F Prime v4.4 Svc/Ccsds.

TM frame (1024 B, F Prime default): 6-byte primary header | data field | FECF.
FECF / TC FECF: CRC-16-CCITT (poly 0x1021, init 0xFFFF) -> binascii.crc_hqx.
"""
from __future__ import annotations

import binascii
import struct
from dataclasses import dataclass, field

TM_FRAME_LEN = 1024
SCID = 0x0044          # ComCfg.SpacecraftId (F Prime default)
IDLE_APID = 0x7FF


def crc16(b: bytes) -> int:
    return binascii.crc_hqx(b, 0xFFFF)


@dataclass
class TmFrame:
    scid: int
    vcid: int
    mc_count: int
    vc_count: int
    fhp: int
    data: bytes


def parse_tm_frame(f: bytes) -> TmFrame | None:
    """Return the frame if the FECF checks, else None (frame discarded)."""
    if len(f) < 8 or crc16(f[:-2]) != struct.unpack(">H", f[-2:])[0]:
        return None
    w0, mc, vc, dfs = struct.unpack_from(">HBBH", f, 0)
    scid = (w0 >> 4) & 0x3FF
    vcid = (w0 >> 1) & 0x7
    return TmFrame(scid, vcid, mc, vc, dfs & 0x7FF, f[6:-2])


@dataclass
class SpacePacket:
    apid: int
    seq: int
    is_tc: bool
    payload: bytes


def parse_space_packets(data: bytes) -> list[SpacePacket]:
    out, off = [], 0
    while off + 6 <= len(data):
        w0, w1, ln = struct.unpack_from(">HHH", data, off)
        apid = w0 & 0x7FF
        n = ln + 1
        if off + 6 + n > len(data):
            break
        if apid != IDLE_APID:
            out.append(SpacePacket(apid, w1 & 0x3FFF, bool(w0 & 0x1000), data[off + 6:off + 6 + n]))
        else:
            break   # idle fill runs to the end of the data field
        off += 6 + n
    return out


def space_packet(apid: int, seq: int, payload: bytes, tc: bool = True) -> bytes:
    w0 = (0 << 13) | ((1 if tc else 0) << 12) | (0 << 11) | (apid & 0x7FF)
    w1 = (0b11 << 14) | (seq & 0x3FFF)
    return struct.pack(">HHH", w0, w1, len(payload) - 1) + payload


def tc_frame(payload: bytes, frame_seq: int, scid: int = SCID, vcid: int = 0, bypass: bool = True) -> bytes:
    """TC transfer frame carrying one space packet. Length field = total length - 1."""
    total = 5 + len(payload) + 2
    w0 = (0 << 14) | ((1 if bypass else 0) << 13) | (0 << 12) | (scid & 0x3FF)
    w1 = ((vcid & 0x3F) << 10) | ((total - 1) & 0x3FF)
    body = struct.pack(">HHB", w0, w1, frame_seq & 0xFF) + payload
    return body + struct.pack(">H", crc16(body))


@dataclass
class TmStats:
    frames_ok: int = 0
    frames_bad_crc: int = 0
    frames_lost_mc: int = 0           # inferred from master-channel counter gaps
    packets: int = 0
    packet_gaps: dict = field(default_factory=dict)   # apid -> missing packets (seq count gaps)
    sci_bytes: int = 0
    _last_mc: int | None = None
    _last_seq: dict = field(default_factory=dict)

    def frame(self, fr: TmFrame):
        self.frames_ok += 1
        if self._last_mc is not None:
            gap = (fr.mc_count - self._last_mc - 1) & 0xFF
            self.frames_lost_mc += gap
        self._last_mc = fr.mc_count

    def packet(self, sp: SpacePacket):
        self.packets += 1
        last = self._last_seq.get(sp.apid)
        if last is not None:
            gap = (sp.seq - last - 1) & 0x3FFF
            if gap:
                self.packet_gaps[sp.apid] = self.packet_gaps.get(sp.apid, 0) + gap
        self._last_seq[sp.apid] = sp.seq
