"""Ground-side generation of F Prime command sequences and FileUplink packets.

Time-tagged commanding works the way F Prime missions do it: the ground builds a
binary sequence with ABSOLUTE time tags (on-board clock), uplinks it as a file
(Svc.FileUplink: START / DATA / END packets with a CFDP modular checksum), then
commands CmdSequencer CS_RUN on it. Time tags are interpreted by the on-board
clock, so on-board clock error becomes command timing error.

Formats verified against fprime-seqgen output (tests/test_sequences.py) and
F Prime v4.4.2 Fw/FilePacket, CFDP/Checksum.
"""
from __future__ import annotations

import struct
import zlib

REC_ABSOLUTE, REC_RELATIVE = 0, 1
TB_SC_TIME = 3
FILE_START, FILE_DATA, FILE_END = 0, 1, 2
PKT_FILE = 3


def build_sequence(records, timebase=TB_SC_TIME, context=0xFF) -> bytes:
    """records: list of (descriptor, seconds, useconds, command_packet_bytes)."""
    body = b"".join(struct.pack(">BIII", d, s, us, len(c)) + c for d, s, us, c in records)
    header = struct.pack(">IIHB", len(body) + 4, len(records), timebase, context)
    data = header + body
    return data + struct.pack(">I", zlib.crc32(data) & 0xFFFFFFFF)


def cfdp_checksum(data: bytes) -> int:
    """CFDP modular checksum: sum of big-endian 32-bit words (zero-padded), mod 2^32."""
    pad = data + b"\x00" * (-len(data) % 4)
    return sum(struct.unpack(f">{len(pad) // 4}I", pad)) & 0xFFFFFFFF


def _path(p: str) -> bytes:
    b = p.encode()
    return struct.pack(">B", len(b)) + b


def file_uplink_packets(data: bytes, dest: str, src: str = "ground", chunk: int = 256) -> list[bytes]:
    """F Prime file packets (with the FW_PACKET_FILE descriptor), in order."""
    out, seq = [], 0
    out.append(struct.pack(">HBII", PKT_FILE, FILE_START, seq, len(data)) + _path(src) + _path(dest))
    for off in range(0, len(data), chunk):
        seq += 1
        part = data[off:off + chunk]
        out.append(struct.pack(">HBIIH", PKT_FILE, FILE_DATA, seq, off, len(part)) + part)
    seq += 1
    out.append(struct.pack(">HBII", PKT_FILE, FILE_END, seq, cfdp_checksum(data)))
    return out
