"""Declarative fault injection.

Faults act ONLY on the physical world, device models, actuators or the RF link.
Flight software is never told; ground truth of what was injected is logged to
faults.parquet for scoring.

Scenario spec (see scenario.schema.FaultSpec):
  - id, type, target, onset_s (number or Dist), duration_s (None = permanent),
    severity (number or Dist), intermittent {on_s, off_s} (numbers or Dists),
    params {...}, cascade [{when: "<expr on truth>", then: {<FaultSpec>}}]
Random draws use the named seed stream "fault.<id>", so they are reproducible
and independent of every other random stream.
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field

import numpy as np
import pandas as pd

from fdirsim.devices.models import seu_event
from fdirsim.comms import ccsds
from fdirsim.scenario.schema import FaultSpec
from fdirsim.seeds import draw

# --------------------------------------------------------------------------- effects
# each: (apply(sim, f, sev), revert(sim, f)); `f` is the ActiveFault


def _rw_index(target):
    return int(str(target).replace("rw", "")) - 1


def rw_friction(sim, f, sev):
    k = _rw_index(f.spec.target)
    rw = sim.world.rws.ReactionWheelData[k]
    f.saved = (rw.fCoulomb, rw.cViscous)
    rw.fCoulomb = rw.fCoulomb * sev
    rw.cViscous = max(rw.cViscous, 1e-9) * sev


def rw_friction_rv(sim, f):
    k = _rw_index(f.spec.target)
    rw = sim.world.rws.ReactionWheelData[k]
    rw.fCoulomb, rw.cViscous = f.saved


def rw_stuck(sim, f, sev):
    # seized bearing: Coulomb friction above the 4 mN m motor authority -> wheel stops and no
    # longer responds. (Basilisk's friction model parks it within ~10 rpm of zero; larger values
    # misbehave numerically near zero speed -- see fidelity ledger.)
    k = _rw_index(f.spec.target)
    rw = sim.world.rws.ReactionWheelData[k]
    f.saved = (rw.fCoulomb, rw.cViscous)
    rw.fCoulomb = 0.006
    rw.cViscous = 1e-5


def rw_failed(sim, f, sev):
    k = _rw_index(f.spec.target)
    sim.act.faults[f"rw_failed{k}"] = True
    sim.dev["rw"].faults[f"failed{k}"] = True


def rw_failed_rv(sim, f):
    k = _rw_index(f.spec.target)
    sim.act.faults.pop(f"rw_failed{k}", None)
    sim.dev["rw"].faults.pop(f"failed{k}", None)


def _devflag(dev, key, value=True):
    def apply(sim, f, sev):
        sim.dev[dev].faults[key] = value

    def revert(sim, f):
        sim.dev[dev].faults.pop(key, None)
    return apply, revert


def gyro_bias_jump(sim, f, sev):
    axis = np.asarray(f.spec.params.get("axis", [1.0, 0.0, 0.0]), float)
    axis = axis / np.linalg.norm(axis)
    sim.dev["gyro"].faults["bias_jump"] = axis * math.radians(sev) / 3600.0   # severity in deg/h


def css_fail(sim, f, sev):
    i = int(str(f.spec.target or "css0").replace("css", ""))
    sim.dev["css"].faults[f"failed{i}"] = True


def css_fail_rv(sim, f):
    i = int(str(f.spec.target or "css0").replace("css", ""))
    sim.dev["css"].faults.pop(f"failed{i}", None)


def _panels(sim, target):
    return [p for p in sim.power.panels if target in (None, "all", p["name"])]


def solar_degrade(sim, f, sev):
    f.saved = [(p, p["degradation"]) for p in _panels(sim, f.spec.target)]
    for p, d in f.saved:
        p["degradation"] = d * (1.0 - sev)


def solar_degrade_rv(sim, f):
    for p, d in f.saved:
        p["degradation"] = d


def solar_deploy_fail(sim, f, sev):
    # wing stays stowed: no power. (Drag/SRP/inertia keep the deployed geometry: see ledger.)
    f.saved = [(p, p["deployed"]) for p in _panels(sim, f.spec.target or "wing1")]
    for p, _ in f.saved:
        p["deployed"] = False


def solar_deploy_fail_rv(sim, f):
    for p, d in f.saved:
        p["deployed"] = d


def battery_cell_fail(sim, f, sev):
    sim.power.batt.cells_failed += 1


def battery_cell_fail_rv(sim, f):
    sim.power.batt.cells_failed -= 1


def battery_capacity_loss(sim, f, sev):
    b = sim.power.batt
    f.saved = b.capacity_scale
    q_frac = b.q_ah / max(b.capacity_ah(), 1e-9)
    b.capacity_scale *= (1.0 - sev)
    b.q_ah = min(b.q_ah, b.capacity_ah() * min(q_frac, 1.0))


def heater_stuck(value):
    def apply(sim, f, sev):
        sim.act.faults["heater_stuck"] = value

    def revert(sim, f):
        sim.act.faults.pop("heater_stuck", None)
    return apply, revert


def mag_fault(sim, f, sev):
    mode = f.spec.params.get("mode", "offset")
    if mode == "stuck":
        sim.dev["mag"].faults["stuck_counts"] = [int(x) for x in f.spec.params.get("counts", [0, 0, 0])]
    else:
        sim.dev["mag"].faults["offset_T"] = np.asarray(f.spec.params.get("offset_nT", [sev * 1000, 0, 0])) * 1e-9


def mag_fault_rv(sim, f):
    sim.dev["mag"].faults.pop("stuck_counts", None)
    sim.dev["mag"].faults.pop("offset_T", None)


def obc_reset(sim, f, sev):
    sim.obc_reset(sim._t, "fault:obc_reset")


def seu(sim, f, sev):
    """Single-event upset: flip one bit in a registered FSW memory region (sent as a physical event)."""
    region = int(f.spec.params.get("region", 0))
    rng = f.rng
    off = int(f.spec.params.get("byte", rng.integers(0, int(f.spec.params.get("region_len", 32)))))
    bit = int(f.spec.params.get("bit", rng.integers(0, 8)))
    sim.pending_seu.append(seu_event(region, off, bit))
    f.detail = f"region {region} byte {off} bit {bit}"


def tx_degrade(sim, f, sev):
    sim.comms.faults["tx_power_scale"] = max(1e-3, 1.0 - sev)


def tx_degrade_rv(sim, f):
    sim.comms.faults.pop("tx_power_scale", None)


def tx_fail(sim, f, sev):
    sim.act.faults["tx_stuck_off"] = True


def tx_fail_rv(sim, f):
    sim.act.faults.pop("tx_stuck_off", None)


def rx_fail(sim, f, sev):
    sim.comms.faults["rx_failed"] = True


def rx_fail_rv(sim, f):
    sim.comms.faults.pop("rx_failed", None)


def bad_uplink(sim, f, sev):
    """Malformed / out-of-order command at the next contact. params.kind:
    bad_crc | bad_length | replay (old sequence count) | bad_opcode"""
    gs = sim.comms
    kind = f.spec.params.get("kind", "bad_crc")
    if kind == "bad_opcode":
        import struct as _s
        pkt = _s.pack(">HI", 0, 0x0BADC0DE) + b"\x00"
        fr = ccsds.tc_frame(ccsds.space_packet(0, gs.up_seq, pkt), gs.tc_frame_seq)
        gs.up_seq = (gs.up_seq + 1) & 0x3FFF
    else:
        pkt = gs.dict.encode_command("Flight.modeMgr.SET_MODE", "SAFE")
        seq = (gs.up_seq - 5) & 0x3FFF if kind == "replay" else gs.up_seq
        fr = bytearray(ccsds.tc_frame(ccsds.space_packet(0, seq, pkt), gs.tc_frame_seq))
        if kind == "bad_crc":
            fr[-1] ^= 0xFF
        elif kind == "bad_length":
            fr[3] ^= 0x07
        fr = bytes(fr)
        if kind != "replay":
            gs.up_seq = (gs.up_seq + 1) & 0x3FFF
    gs.raw_uplink_queue.append(fr)
    f.detail = kind


def _none(sim, f):
    pass


FAULT_TYPES = {
    "rw_friction": (rw_friction, rw_friction_rv),
    "rw_stuck": (rw_stuck, rw_friction_rv),
    "rw_failed": (rw_failed, rw_failed_rv),
    "gyro_bias_jump": (gyro_bias_jump, lambda s, f: s.dev["gyro"].faults.pop("bias_jump", None)),
    "gyro_dropout": _devflag("gyro", "dropout"),
    "gyro_stuck": _devflag("gyro", "stuck"),
    "st_blind": _devflag("st", "blinded"),
    "st_outage": _devflag("st", "failed"),
    "st_frozen": _devflag("st", "frozen"),
    "css_fail": (css_fail, css_fail_rv),
    "solar_degrade": (solar_degrade, solar_degrade_rv),
    "solar_deploy_fail": (solar_deploy_fail, solar_deploy_fail_rv),
    "battery_cell_fail": (battery_cell_fail, battery_cell_fail_rv),
    "battery_capacity_loss": (battery_capacity_loss, _none),       # irreversible
    "heater_stuck_on": heater_stuck(True),
    "heater_stuck_off": heater_stuck(False),
    "mag_fault": (mag_fault, mag_fault_rv),
    "mag_dropout": _devflag("mag", "dropout"),
    "obc_reset": (obc_reset, _none),
    "seu": (seu, _none),
    "tx_degrade": (tx_degrade, tx_degrade_rv),
    "tx_fail": (tx_fail, tx_fail_rv),
    "rx_fail": (rx_fail, rx_fail_rv),
    "bad_uplink": (bad_uplink, _none),
}
INSTANT = {"obc_reset", "seu", "bad_uplink", "battery_capacity_loss"}


@dataclass
class ActiveFault:
    spec: FaultSpec
    rng: np.random.Generator
    onset: float
    end: float | None
    severity: float
    on_s: float | None = None
    off_s: float | None = None
    active: bool = False
    done: bool = False
    saved: object = None
    detail: str = ""
    parent: str | None = None


class FaultInjector:
    def __init__(self, scenario):
        self.specs = list(scenario.faults)
        self.faults: list[ActiveFault] = []
        self.log: list[dict] = []
        self._fired_cascades: set = set()
        self.seeds = None

    def _make(self, spec: FaultSpec, t0=0.0, parent=None):
        if spec.type not in FAULT_TYPES:
            raise ValueError(f"unknown fault type {spec.type}")
        rng = self.seeds.rng(f"fault.{spec.id}")
        onset = t0 + draw(spec.onset_s, rng)
        dur = draw(spec.duration_s, rng) if spec.duration_s is not None else None
        sev = draw(spec.severity, rng)
        f = ActiveFault(spec, rng, onset, onset + dur if dur is not None else None, sev, parent=parent)
        if spec.intermittent:
            f.on_s = draw(spec.intermittent["on_s"], rng)
            f.off_s = draw(spec.intermittent["off_s"], rng)
        return f

    def attach(self, sim):
        self.seeds = sim.seeds
        sim.pending_seu = []
        if not hasattr(sim.comms, "raw_uplink_queue"):
            sim.comms.raw_uplink_queue = []
        self.faults = [self._make(s) for s in self.specs]

    def _set(self, sim, f, on, t):
        ap, rv = FAULT_TYPES[f.spec.type]
        if on and not f.active:
            ap(sim, f, f.severity)
            f.active = True
            self.log.append({"t": t, "id": f.spec.id, "type": f.spec.type, "target": f.spec.target, "event": "on",
                             "severity": f.severity, "detail": f.detail, "parent": f.parent})
        elif not on and f.active:
            rv(sim, f)
            f.active = False
            self.log.append({"t": t, "id": f.spec.id, "type": f.spec.type, "target": f.spec.target, "event": "off",
                             "severity": f.severity, "detail": f.detail, "parent": f.parent})

    def update(self, sim, t, tr):
        sim._t = t
        for f in self.faults:
            if f.done or t < f.onset:
                continue
            if f.spec.type in INSTANT:
                self._set(sim, f, True, t)
                f.active = False
                f.done = True
                continue
            if f.end is not None and t >= f.end:
                self._set(sim, f, False, t)
                f.done = True
                continue
            on = True
            if f.on_s is not None:
                cyc = f.on_s + f.off_s
                on = ((t - f.onset) % cyc) < f.on_s
            self._set(sim, f, on, t)
        # cascades: evaluated on truth once per second
        if int(round(t * 10)) % 10 == 0:
            env = {"t": t, "soc": sim.power.batt.soc, "battery_temp_c": sim.temps.get("battery", 0.0),
                   "rate_deg_s": math.degrees(float(np.linalg.norm(tr.omega_BN_B))),
                   "max_wheel_rpm": float(np.max(np.abs(tr.wheel_speeds)) * 60 / (2 * math.pi)),
                   "active": {f.spec.id for f in self.faults if f.active or (f.done and f.spec.type in INSTANT)}}
            for f in list(self.faults):
                for j, c in enumerate(f.spec.cascade):
                    key = (f.spec.id, j)
                    if key in self._fired_cascades or not (f.active or f.done):
                        continue
                    if eval(c["when"], {"__builtins__": {}, "math": math}, env):   # expressions come from scenario files
                        self._fired_cascades.add(key)
                        child = FaultSpec.model_validate({**c["then"], "onset_s": c["then"].get("onset_s", 0.0)})
                        self.faults.append(self._make(child, t0=t, parent=f.spec.id))

    def frame_log(self) -> pd.DataFrame:
        return pd.DataFrame(self.log)
