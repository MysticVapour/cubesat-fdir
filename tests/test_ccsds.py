import struct

from fdirsim.comms import ccsds
from fdirsim.comms.link import fer_from_margin, fspl_db


def _tm_frame(payload_packets: bytes, mc=0, vc=0):
    data = payload_packets + ccsds.space_packet(ccsds.IDLE_APID, 0, b"\x00" * 10, tc=False)
    data = data + b"\x00" * (1024 - 8 - len(data))
    w0 = (ccsds.SCID << 4) | (1 << 1)
    body = struct.pack(">HBBH", w0, mc, vc, 0) + data
    return body + struct.pack(">H", ccsds.crc16(body))


def test_tm_frame_roundtrip_and_crc_rejection():
    sp = ccsds.space_packet(1, 42, b"\x00\x01hello", tc=False)
    f = _tm_frame(sp, mc=7)
    fr = ccsds.parse_tm_frame(f)
    assert fr.scid == ccsds.SCID and fr.mc_count == 7
    pk = ccsds.parse_space_packets(fr.data)
    assert len(pk) == 1 and pk[0].apid == 1 and pk[0].seq == 42 and pk[0].payload == b"\x00\x01hello"
    bad = bytearray(f)
    bad[100] ^= 0x10
    assert ccsds.parse_tm_frame(bytes(bad)) is None


def test_tc_frame_fields():
    f = ccsds.tc_frame(ccsds.space_packet(0, 5, b"\x00\x00abcd"), frame_seq=9)
    assert (struct.unpack(">H", f[2:4])[0] & 0x3FF) + 1 == len(f)
    assert struct.unpack(">H", f[0:2])[0] & 0x3FF == ccsds.SCID
    assert ccsds.crc16(f[:-2]) == struct.unpack(">H", f[-2:])[0]


def test_frame_loss_counter_gaps():
    st = ccsds.TmStats()
    for mc in (0, 1, 2, 5, 6):
        st.frame(ccsds.TmFrame(0x44, 1, mc, mc, 0, b""))
    assert st.frames_lost_mc == 2


def test_link_physics_sanity():
    # free-space loss at 2.25 GHz, 1000 km: 20 log10(4 pi d f / c) ~= 159.5 dB
    assert abs(fspl_db(1.0e6, 2.25e9) - 159.5) < 0.1
    assert fer_from_margin(3.0) < 1e-5 and fer_from_margin(0.0) == 0.5 and fer_from_margin(-3.0) > 0.99
