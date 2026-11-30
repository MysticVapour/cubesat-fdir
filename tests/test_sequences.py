"""Ground-generated sequences / file packets must match F Prime's own tools byte for byte."""
import pytest

from fdirsim.bridge.fsw_process import FSW_DICT
from fdirsim.comms import sequences as S
from fdirsim.scenario.schema import REPO_ROOT

SAFE_BIN = REPO_ROOT / "fsw" / "build-artifacts" / "seq" / "safe.bin"
pytestmark = pytest.mark.skipif(not SAFE_BIN.exists() or not FSW_DICT.exists(), reason="FSW not built")


def test_sequence_matches_fprime_seqgen():
    from fdirsim.comms.fprime_dict import Dictionary
    d = Dictionary(FSW_DICT)
    recs = [(S.REC_RELATIVE, 0, 0, d.encode_command("Flight.modeMgr.SET_MODE", "SAFE")),
            (S.REC_RELATIVE, 0, 0, d.encode_command("Flight.eps.HEATER_MODE", 0))]
    assert S.build_sequence(recs) == SAFE_BIN.read_bytes()


def test_cfdp_checksum_word_sum():
    assert S.cfdp_checksum(b"\x00\x00\x00\x01\x00\x00\x00\x02") == 3
    assert S.cfdp_checksum(b"\x01") == 0x01000000          # trailing byte is the MSB of a padded word


def test_file_packets_structure():
    pk = S.file_uplink_packets(b"x" * 600, "seq/a.bin", chunk=256)
    assert [p[2] for p in pk] == [S.FILE_START, S.FILE_DATA, S.FILE_DATA, S.FILE_DATA, S.FILE_END]
