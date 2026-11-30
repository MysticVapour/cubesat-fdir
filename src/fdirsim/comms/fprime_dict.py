"""F Prime dictionary-driven packet codec (ground side).

F Prime v4 serialisation (default config): big-endian; packet descriptor U16
(equal to the CCSDS APID: 0 command, 1 telemetry, 2 event); channel/event/opcode
ids U32; time tag = U16 time base, U8 context, U32 seconds, U32 microseconds;
strings carry a FwSizeStoreType (U64 on this platform) length prefix; bool
true = 0xFF. A telemetry packet holds one or more (id, time, value) records.
"""
from __future__ import annotations

import json
import struct
from dataclasses import dataclass
from pathlib import Path

PKT_COMMAND, PKT_TELEM, PKT_LOG, PKT_FILE = 0, 1, 2, 3
_PRIM = {"U8": ">B", "I8": ">b", "U16": ">H", "I16": ">h", "U32": ">I", "I32": ">i", "U64": ">Q", "I64": ">q",
         "F32": ">f", "F64": ">d", "bool": ">?"}


@dataclass
class TlmSample:
    name: str
    t: float
    value: object


@dataclass
class EventRec:
    name: str
    severity: str
    t: float
    args: list
    text: str


class Dictionary:
    def __init__(self, path: str | Path):
        d = json.loads(Path(path).read_text())
        self.types = {t["qualifiedName"]: t for t in d["typeDefinitions"]}
        self.chan = {c["id"]: c for c in d["telemetryChannels"]}
        self.chan_by_name = {c["name"]: c for c in d["telemetryChannels"]}
        self.events = {e["id"]: e for e in d["events"]}
        self.cmds = {c["name"]: c for c in d["commands"]}
        self.meta = d["metadata"]

    # ---------------------------------------------------------------- decode
    def _dec(self, t: dict, b: bytes, off: int):
        kind = t.get("kind")
        name = t["name"]
        if name in _PRIM:
            fmt = _PRIM[name]
            return struct.unpack_from(fmt, b, off)[0], off + struct.calcsize(fmt)
        if kind == "string":
            (n,) = struct.unpack_from(">Q", b, off)
            return b[off + 8:off + 8 + n].decode(errors="replace"), off + 8 + n
        td = self.types[name]
        if td["kind"] == "alias":
            return self._dec(td["underlyingType"], b, off)
        if td["kind"] == "enum":
            v, off = self._dec(td["representationType"], b, off)
            names = {c["value"]: c["name"] for c in td["enumeratedConstants"]}
            return names.get(v, v), off
        if td["kind"] == "array":
            out = []
            for _ in range(td["size"]):
                v, off = self._dec(td["elementType"], b, off)
                out.append(v)
            return out, off
        if td["kind"] == "struct":
            out = {}
            for m, mt in sorted(td["members"].items(), key=lambda kv: kv[1].get("index", 0)):
                v, off = self._dec(mt["type"], b, off)
                out[m] = v
            return out, off
        raise ValueError(f"cannot decode type {t}")

    @staticmethod
    def _time(b, off):
        base, ctx, s, us = struct.unpack_from(">HBII", b, off)
        return s + us * 1e-6, off + 11

    def decode_packet(self, b: bytes) -> list:
        """Decode one F Prime com packet into a list of TlmSample / EventRec."""
        if len(b) < 2:
            return []
        (desc,) = struct.unpack_from(">H", b, 0)
        if desc == PKT_TELEM:
            out, off = [], 2
            while off + 15 <= len(b):
                (cid,) = struct.unpack_from(">I", b, off)
                t, off = self._time(b, off + 4)
                c = self.chan.get(cid)
                if c is None:
                    break
                v, off = self._dec(c["type"], b, off)
                out.append(TlmSample(c["name"], t, v))
            return out
        if desc == PKT_LOG:
            (eid,) = struct.unpack_from(">I", b, 2)
            t, off = self._time(b, 6)
            e = self.events.get(eid)
            if e is None:
                return []
            args = []
            for p in e["formalParams"]:
                v, off = self._dec(p["type"], b, off)
                args.append(v)
            try:
                text = e["format"].replace("{x}", "{}").format(*args)
            except Exception:
                text = e["format"]
            return [EventRec(e["name"], e["severity"], t, args, text)]
        return []

    # ---------------------------------------------------------------- encode
    def _enc(self, t: dict, v) -> bytes:
        name = t["name"]
        if name in _PRIM:
            return struct.pack(_PRIM[name], v)
        if t.get("kind") == "string":
            s = str(v).encode()
            return struct.pack(">Q", len(s)) + s
        td = self.types[name]
        if td["kind"] == "alias":
            return self._enc(td["underlyingType"], v)
        if td["kind"] == "enum":
            if isinstance(v, str):
                v = {c["name"]: c["value"] for c in td["enumeratedConstants"]}[v]
            return self._enc(td["representationType"], v)
        if td["kind"] == "array":
            return b"".join(self._enc(td["elementType"], x) for x in v)
        raise ValueError(f"cannot encode {t}")

    def encode_command(self, name: str, *args) -> bytes:
        c = self.cmds[name]
        params = c["formalParams"]
        if len(params) != len(args):
            raise ValueError(f"{name} takes {len(params)} args")
        return struct.pack(">HI", PKT_COMMAND, c["opcode"]) + b"".join(
            self._enc(p["type"], a) for p, a in zip(params, args))
