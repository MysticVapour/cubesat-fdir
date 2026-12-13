"""RF link + ground segment (sim side). The ground sees only frames that survive the link.

Pieces:
  PassPlanner   -- ground's own pass predictions (J2 mean-element propagation of the
                   initial state, i.e. imperfect orbit knowledge), shared-station booking
                   with background demand, one spacecraft antenna (overlaps -> longest wins),
                   per-pass weather / station outage draws.
  Modem         -- spacecraft radio: TX FIFO (frames), rate from adaptive link budget,
                   reports free slots to FSW (back-pressure), uplink carrier lock.
  Channel       -- link budget per tick (range, elevation, antenna pattern, atmosphere,
                   scintillation), coded-link frame-error "waterfall", light-time delay.
  GroundStation -- TM frame/packet decoding, sequence-gap stats, telemetry/event store
                   with ground processing delay, TC uplink with mission sequence counters.
  Operator      -- anomaly -> (staffing-dependent lognormal delay) -> command, bounded by
                   the next contact; routine: commission to NOMINAL, clock correlation.
"""
from __future__ import annotations

import math
import random
import struct
from collections import deque
from dataclasses import dataclass, field
from datetime import timedelta

import numpy as np
import pandas as pd

from fdirsim.bridge.fsw_process import FSW_DICT
from fdirsim.bridge.protocol import DeviceFrame
from fdirsim.comms import ccsds
from fdirsim.comms.fprime_dict import Dictionary, EventRec, TlmSample
from fdirsim.scenario.schema import resolve_configs
from fdirsim.sim.world import MU_EARTH, R_EARTH, J2_EARTH, initial_rv, parse_epoch, wgs84_ecef

C_LIGHT = 299_792_458.0
K_BOLTZ_DB = -228.6
FRAME_BITS = ccsds.TM_FRAME_LEN * 8


# ============================================================================ pass planning
def rv2coe(r, v, mu=MU_EARTH):
    h = np.cross(r, v)
    n = np.cross([0, 0, 1.0], h)
    rn, vn = np.linalg.norm(r), np.linalg.norm(v)
    e_vec = ((vn**2 - mu / rn) * r - (r @ v) * v) / mu
    e = np.linalg.norm(e_vec)
    a = 1 / (2 / rn - vn**2 / mu)
    i = math.acos(h[2] / np.linalg.norm(h))
    raan = math.atan2(n[1], n[0])
    argp = math.atan2((np.cross(n, e_vec) @ h) / np.linalg.norm(h), n @ e_vec) if e > 1e-8 else 0.0
    nu = math.atan2((np.cross(e_vec, r) @ h) / np.linalg.norm(h), e_vec @ r) if e > 1e-8 else \
        math.atan2((np.cross(n, r) @ h) / np.linalg.norm(h), n @ r)
    E = 2 * math.atan(math.sqrt((1 - e) / (1 + e)) * math.tan(nu / 2))
    M = E - e * math.sin(E)
    return a, e, i, raan, argp, M


def j2_positions(coe, t):
    """Vectorised J2-secular propagation -> inertial positions (m) at times t (s)."""
    a, e, i, raan0, argp0, M0 = coe
    n = math.sqrt(MU_EARTH / a**3)
    p = a * (1 - e * e)
    k = 1.5 * n * J2_EARTH * (R_EARTH / p) ** 2
    raan = raan0 - k * math.cos(i) * t
    argp = argp0 + k * (2 - 2.5 * math.sin(i) ** 2) * t
    M = M0 + (n + k * math.sqrt(1 - e * e) * (1 - 1.5 * math.sin(i) ** 2)) * t
    E = M.copy()
    for _ in range(6):
        E = E - (E - e * np.sin(E) - M) / (1 - e * np.cos(E))
    nu = 2 * np.arctan2(np.sqrt(1 + e) * np.sin(E / 2), np.sqrt(1 - e) * np.cos(E / 2))
    r = a * (1 - e * np.cos(E))
    u = argp + nu
    cO, sO, ci, si = np.cos(raan), np.sin(raan), math.cos(i), math.sin(i)
    x = r * (cO * np.cos(u) - sO * np.sin(u) * ci)
    y = r * (sO * np.cos(u) + cO * np.sin(u) * ci)
    z = r * (np.sin(u) * si)
    return np.stack([x, y, z], axis=1)


def gmst_rad(unix_s):
    d = unix_s / 86400.0 + 2440587.5 - 2451545.0
    return np.radians((280.46061837 + 360.98564736629 * d) % 360.0)


@dataclass
class Pass:
    station: str
    aos: float
    los: float
    max_el: float
    available: bool = True       # not already taken by another customer
    booked: bool = False
    weather_out: bool = False
    note: str = ""
    # filled during the run
    link_s: float = 0.0
    frames_down: int = 0
    frames_ok: int = 0
    bytes_up: int = 0
    max_rate: int = 0


class PassPlanner:
    def __init__(self, scenario, ground, epoch_unix, rng: np.random.Generator, horizon_s):
        self.ground = ground
        r0, v0 = initial_rv(scenario.orbit, parse_epoch(scenario.epoch_utc))
        coe = rv2coe(np.asarray(r0), np.asarray(v0))
        t = np.arange(0.0, horizon_s + 600.0, 10.0)
        rN = j2_positions(coe, t)
        th = gmst_rad(epoch_unix + t)
        c, s = np.cos(th), np.sin(th)
        rP = np.stack([c * rN[:, 0] + s * rN[:, 1], -s * rN[:, 0] + c * rN[:, 1], rN[:, 2]], axis=1)
        self.passes: list[Pass] = []
        sch = ground["scheduling"]
        for st in ground["stations"]:
            g = wgs84_ecef(st["lat_deg"], st["lon_deg"], st["alt_m"])
            la, lo = math.radians(st["lat_deg"]), math.radians(st["lon_deg"])
            up = np.array([math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la)])
            d = rP - g
            el = np.degrees(np.arcsin((d @ up) / np.linalg.norm(d, axis=1)))
            above = el > st["mask_deg"]
            edges = np.flatnonzero(np.diff(above.astype(int)))
            starts = [i + 1 for i in edges if not above[i]]
            for i0 in starts:
                j = i0
                while j < len(above) and above[j]:
                    j += 1
                if j >= len(above):
                    break
                self.passes.append(Pass(st["name"], float(t[i0]), float(t[j - 1]), float(el[i0:j].max())))
        self.passes.sort(key=lambda p: p.aos)
        # availability (other customers), weather / station outages
        for p in self.passes:
            p.available = rng.random() >= sch["background_demand"]
            p.weather_out = rng.random() < (sch["weather_outage_prob"] + sch["station_outage_prob"])
            if not p.available:
                p.note = "taken by another customer"
        # booking: every available pass long enough; one spacecraft antenna -> resolve overlaps
        cands = [p for p in self.passes if p.available and p.los - p.aos >= sch["min_pass_s"]]
        for p in cands:
            clash = [q for q in self.passes if q.booked and q.aos < p.los and p.aos < q.los]
            if not clash:
                p.booked = True
            elif all((p.los - p.aos) > (q.los - q.aos) for q in clash):
                for q in clash:
                    q.booked, q.note = False, "lost conflict (single antenna)"
                p.booked = True
            else:
                p.note = "lost conflict (single antenna)"
        self.lead = sch["booking_lead_time_s"]

    def current(self, t) -> Pass | None:
        for p in self.passes:
            if p.booked and p.aos - 30 <= t <= p.los + 30:
                return p
            if p.aos > t + 60:
                break
        return None

    def next_booked(self, t) -> Pass | None:
        for p in self.passes:
            if p.booked and p.aos > t:
                return p
        return None


# ============================================================================ link budget
def fspl_db(range_m, f_hz):
    return 20 * math.log10(4 * math.pi * range_m * f_hz / C_LIGHT)


def fer_from_margin(margin_db):
    """Coded-link frame error rate vs Eb/N0 margin over the decoder threshold (steep waterfall)."""
    return 1.0 / (1.0 + math.exp(min(60.0, margin_db / 0.25)))


@dataclass
class LinkState:
    up: bool = False
    elev_deg: float = 0.0
    range_m: float = 0.0
    rate_bps: int = 0
    margin_db: float = 0.0
    ul_margin_db: float = 0.0
    station: str = ""


# ============================================================================ ground segment
@dataclass
class Anomaly:
    t_visible: float
    kind: str
    detail: str
    t_decision: float | None = None
    t_cmd_sent: float | None = None
    action: str = ""


class GroundSegment:
    """Radio modem + RF channel + ground stations + operator, as one `comms` object for Simulation."""

    def __init__(self, scenario, sim_seeds, fifo_frames: int = 32, auto_commission: bool = True,
                 extra_one_way_delay_s: float = 0.0):
        self.sc = scenario
        craft, ground = resolve_configs(scenario)
        self.cfg_c = craft["comms"]
        self.cfg_g = ground
        self.rng = sim_seeds.rng("comms.channel")
        self.op_rng = sim_seeds.rng("ground.operator")
        self.epoch_unix = parse_epoch(scenario.epoch_utc).timestamp()
        self.planner = PassPlanner(scenario, ground, self.epoch_unix, sim_seeds.rng("ground.planning"),
                                   scenario.duration_s)
        self.stations = {s["name"]: s for s in ground["stations"]}
        self.dict = Dictionary(FSW_DICT)
        self.fifo: deque[bytes] = deque()
        self.fifo_cap = fifo_frames
        self.credit = 0.0
        self.lock_since = None
        self.link = LinkState()
        self.extra_delay = extra_one_way_delay_s
        self.in_flight_down: list[tuple[float, bytes]] = []   # (arrival time, frame)
        self.in_flight_up: list[tuple[float, bytes]] = []
        self.proc_delay = ground["ground_processing_delay_s"]
        self.stats = ccsds.TmStats()
        # ground knowledge
        self.tlm_latest: dict[str, tuple[float, float, object]] = {}   # name -> (t_visible, t_obc, value)
        self.ground_events: list[dict] = []
        self.pending_visible: list[tuple[float, object, float]] = []    # (t_visible, record, t_rx)
        self.clock_pairs: list[tuple[float, float]] = []                # (t_true_est_tx, t_obc)
        # uplink
        self.cmd_queue: deque[tuple[str, tuple, str]] = deque()        # (cmd name, args, why)
        self.up_seq = 0                 # APID 0 (commands); other APIDs in up_seq_apid
        self.up_seq_apid = {}
        self.tt_count = 0
        self.awaiting: list[dict] = []
        self.clock_log: list[dict] = []
        self.tc_frame_seq = 0
        self.up_credit = 0.0
        self.uplink_log: list[dict] = []
        # operator
        self.auto_commission = auto_commission
        self.saw_ops = False
        self.commissioned = False
        self.anomalies: list[Anomaly] = []
        self.open_anomaly: Anomaly | None = None
        self.link_log: list[dict] = []
        self.sw_tx = False
        self.sc_rx_on = True
        self.faults: dict = {}
        self.acm_target_db = 3.0
        self.planned = sorted(scenario.ground_commands, key=lambda c: c["t"])
        self.auto_commission = auto_commission and scenario.auto_commission
        self.benign = {"PrmFileReadError", "QueueOverflow", "OpCodeDispatched", "OpCodeCompleted"}
        self.last_adjust_t = -1e9
        self.clock_correction_enabled = True
        self.adjusted_pass = None

    # ------------------------------------------------------------------ helpers
    def _visible_station(self, t):
        p = self.planner.current(t)
        if p is None or p.weather_out:
            return p, None
        return p, p.station

    def _budget(self, tr, st, acc, st_r_N):
        c, g = self.cfg_c, self.cfg_g
        el = acc.elevation
        rng = acc.slantRange
        # spacecraft antenna gain toward the station (Gaussian main lobe, -10 dBi floor)
        st_dir_N = np.asarray(st_r_N) - tr.r_N
        st_dir_B = tr.dcm_BN @ (st_dir_N / np.linalg.norm(st_dir_N))
        ax = np.array(c["tx_antenna_axis_b"], float)
        off = math.degrees(math.acos(np.clip(st_dir_B @ ax, -1, 1)))
        g_sc = max(c["tx_antenna_gain_dbi"] - 12 * (off / c["tx_antenna_beamwidth_deg"]) ** 2, -10.0)
        atm = g["low_elev_loss_db_per_airmass"] / max(math.sin(el), 0.05)
        scint = 0.5 * self.rng.normal()
        loss = fspl_db(rng, c["freq_down_hz"]) + g["misc_losses_db"] + atm - scint
        eirp = 10 * math.log10(c["tx_rf_power_w"] * self.faults.get("tx_power_scale", 1.0)) + g_sc
        cn0 = eirp - loss + st["gt_db_k"] - K_BOLTZ_DB
        req = c["required_ebn0_db"] + c["implementation_margin_db"]
        rate, margin = 0, -99.0
        for r in c["downlink_rates_bps"]:
            m = cn0 - 10 * math.log10(r) - c["required_ebn0_db"]
            if m >= c["implementation_margin_db"] + self.acm_target_db:   # adaptive rate keeps a link margin
                rate, margin = r, m
        # uplink: ground EIRP, spacecraft receive G/T (same antenna pattern)
        ul_cn0 = g["ground_eirp_dbw"] - (fspl_db(rng, c["freq_up_hz"]) + g["misc_losses_db"] + atm - scint) \
            + g["spacecraft_rx_gt_db_k"] + (g_sc - c["tx_antenna_gain_dbi"]) - K_BOLTZ_DB
        ul_margin = ul_cn0 - 10 * math.log10(c["uplink_rate_bps"]) - c["required_ebn0_db"]
        return rate, margin, ul_margin, math.degrees(el), rng

    # ------------------------------------------------------------------ per tick (called by Simulation)
    def step(self, t, tr, tx_frames, switches):
        dt = 0.1
        self.sw_tx = bool(switches.get("tx", False))
        # frames handed over by FSW go into the modem FIFO (only if the transmitter is powered)
        for f in tx_frames:
            if self.sw_tx and len(self.fifo) < self.fifo_cap:
                self.fifo.append(f)
        if not self.sw_tx:
            self.fifo.clear()
        p, st_name = self._visible_station(t)
        L = LinkState()
        if st_name is not None:
            acc = self._access[st_name]() if hasattr(self, "_access") else None
            if acc is not None and acc.hasAccess:
                st = self.stations[st_name]
                st_r_N = self._station_r_N(st_name)
                rate, margin, ulm, el, rng = self._budget(tr, st, acc, st_r_N)
                L = LinkState(True, el, rng, rate, margin, ulm, st_name)
                p.link_s += dt
                p.max_rate = max(p.max_rate, rate)
        self.link = L
        # receiver carrier lock (needs ground carrier + positive uplink margin), 5 s acquisition
        if L.up and L.ul_margin_db > 0 and not self.faults.get("rx_failed", False):
            if self.lock_since is None:
                self.lock_since = t
        else:
            self.lock_since = None
        lock = self.lock_since is not None and t - self.lock_since >= 5.0
        # downlink transmission at the adaptive rate
        delay = (L.range_m / C_LIGHT if L.up else 0.0) + self.extra_delay
        if L.up and self.sw_tx and L.rate_bps > 0:
            self.credit += L.rate_bps * dt / FRAME_BITS
            while self.credit >= 1.0 and self.fifo:
                f = self.fifo.popleft()
                self.credit -= 1.0
                p.frames_down += 1
                if self.rng.random() < fer_from_margin(L.margin_db - self.cfg_c["implementation_margin_db"]):
                    if self.rng.random() < 0.5:
                        continue                      # erasure (no sync)
                    b = bytearray(f)                  # uncorrectable: residual bit errors
                    for _ in range(1 + int(self.rng.integers(0, 8))):
                        k = int(self.rng.integers(0, len(b) * 8))
                        b[k // 8] ^= 1 << (k % 8)
                    f = bytes(b)
                self.in_flight_down.append((t + delay, f))
            self.credit = min(self.credit, 2.0)
        else:
            self.credit = 0.0
        # ground side processing
        self._ground_receive(t)
        self._operator(t, lock)
        rx_items = self._uplink(t, L, lock, delay)
        free = self.fifo_cap - len(self.fifo) if (self.sw_tx and L.up and lock) else 0
        if int(round(t * 10)) % 10 == 0:
            self.link_log.append({"t": t, "up": L.up, "station": L.station, "elev": L.elev_deg, "rate": L.rate_bps,
                                  "margin_db": L.margin_db, "ul_margin_db": L.ul_margin_db, "lock": lock,
                                  "tx": self.sw_tx, "fifo": len(self.fifo), "frames_ok": self.stats.frames_ok})
        status = DeviceFrame(struct.pack("<HBBI", free, int(self.sw_tx), int(lock), L.rate_bps if lock else 0))
        return rx_items, status

    # ------------------------------------------------------------------ ground receive
    def _ground_receive(self, t):
        keep = []
        for ta, f in self.in_flight_down:
            if ta > t:
                keep.append((ta, f))
                continue
            fr = ccsds.parse_tm_frame(f)
            if fr is None:
                self.stats.frames_bad_crc += 1
                continue
            self.stats.frame(fr)
            p = self.planner.current(t)
            if p is not None:
                p.frames_ok += 1
            for sp in ccsds.parse_space_packets(fr.data):
                self.stats.packet(sp)
                if sp.apid == 5:
                    self.stats.sci_bytes += max(0, len(sp.payload) - 6)
                    continue
                for rec in self.dict.decode_packet(sp.payload):
                    self.pending_visible.append((t + self.proc_delay, rec, ta))
        self.in_flight_down = keep
        still = []
        for tv, rec, ta in self.pending_visible:
            if tv > t:
                still.append((tv, rec, ta))
                continue
            if isinstance(rec, TlmSample):
                prev = self.tlm_latest.get(rec.name)
                if prev is None or rec.t >= prev[1]:
                    self.tlm_latest[rec.name] = (tv, rec.t, rec.value)
                # clock correlation: (receive time - light time, on-board timestamp) of real-time packets
                # received well after the last correction took effect

            elif isinstance(rec, EventRec):
                self.ground_events.append({"t_visible": tv, "t_obc": rec.t - self.epoch_unix, "name": rec.name,
                                           "severity": rec.severity, "text": rec.text})
                if rec.name.endswith("simHub.TimeMark") and ta > self.last_adjust_t + 60:
                    self.clock_pairs.append((ta - self._last_delay(), rec.t - self.epoch_unix))
                    self.clock_log.append({"t_rx": ta, "t_obc": rec.t - self.epoch_unix, "tick": rec.args[0]})
                for w in list(self.awaiting):
                    if rec.name.endswith(w["event"]) and w["contains"] in rec.text:
                        self.cmd_queue.append(w["then"])
                        self.awaiting.remove(w)
                self._maybe_anomaly(tv, rec)
        self.pending_visible = still

    def _last_delay(self):
        return (self.link.range_m / C_LIGHT if self.link.up else 0.0) + self.extra_delay

    def value(self, short):
        for k, v in self.tlm_latest.items():
            if k.endswith(short):
                return v[2]
        return None

    # ------------------------------------------------------------------ operator
    def _maybe_anomaly(self, tv, rec: EventRec):
        sev = rec.severity
        boot = rec.name.endswith("ModeChange") and "BOOT ->" in rec.text      # routine after any (re)boot
        interesting = not boot and (sev in ("WARNING_HI", "FATAL") or (rec.name.endswith("ModeChange") and
                                                                      ("-> SAFE" in rec.text or "-> DETUMBLE" in rec.text)))
        if not interesting or rec.name.split(".")[-1] in self.benign:
            return
        if self.open_anomaly is None:
            a = Anomaly(tv, rec.name.split(".")[-1], rec.text)
            hr = ((self.epoch_unix + tv) / 3600.0) % 24
            op = self.cfg_g["operator"]
            staffed = op["staffed_hours_utc"][0] <= hr < op["staffed_hours_utc"][1]
            med = op["response_median_staffed_s"] if staffed else op["response_median_unstaffed_s"]
            a.t_decision = tv + float(self.op_rng.lognormal(math.log(med), op["response_sigma"]))
            self.open_anomaly = a
            self.anomalies.append(a)

    def _operator(self, t, lock):
        while self.planned and self.planned[0]["t"] <= t:
            c = self.planned.pop(0)
            if c.get("exec_t") is not None:     # time-tagged: execute on board at sim time exec_t (UTC)
                self.schedule_timetagged([(self.epoch_unix + c["exec_t"], c["cmd"], tuple(c.get("args", [])))],
                                         why=c.get("why", "time-tagged"))
            else:
                self.cmd_queue.append((c["cmd"], tuple(c.get("args", [])), c.get("why", "planned")))
        # routine commissioning: first contact after boot with the vehicle in SAFE -> NOMINAL
        mode = self.value("modeMgr.Mode")
        if self.auto_commission and not self.commissioned and mode == "SAFE" and self.open_anomaly is None:
            self.cmd_queue.append(("Flight.modeMgr.SET_MODE", ("NOMINAL",), "commissioning"))
            self.commissioned = True
        # sensitivity study only (default off): an operator who notices an unplanned reboot that left the
        # vehicle in SAFE without any alarm, and re-commands NOMINAL after the usual response delay
        if self.cfg_g["operator"].get("recommission_after_reboot", False) and self.commissioned:
            if mode == "SAFE" and self.open_anomaly is None and self.saw_ops and lock:
                self._maybe_anomaly(t, EventRec(name="ops.SafeWithoutAlarm", t=self.epoch_unix + t, severity="WARNING_HI",
                                                text="vehicle found in SAFE", args=[]))
            self.saw_ops = self.saw_ops and mode != "SAFE" or mode in ("NOMINAL", "DOWNLINK")
        a = self.open_anomaly
        if a is not None and a.t_decision is not None and t >= a.t_decision and not a.action:
            # classical playbook: if in SAFE and no red limit currently violated, return to NOMINAL
            mask = self.value("limitMon.ViolationMask")
            if mode == "SAFE" and (mask in (None, 0)):
                self.cmd_queue.append(("Flight.modeMgr.SET_MODE", ("NOMINAL",), f"recover from {a.kind}"))
                a.action = "SET_MODE NOMINAL"
            elif mode in ("NOMINAL", "DOWNLINK"):
                a.action = "no action (vehicle nominal)"
            else:
                a.action = "hold (limits still violated or mode unknown)"
            self.open_anomaly = None
        # clock correlation, at most once per pass: packets only age in on-board queues, so
        # (t_obc - t_rx) <= offset - latency; the maximum over a pass plus the calibrated minimum
        # pipeline latency estimates the offset
        p = self.planner.current(t)
        # only samples consistent with the ground's clock model (|o - tt| < 30 s): rejects recorder playback,
        # which can be minutes to hours old and would otherwise masquerade as a huge clock error
        fresh = [o - tt for tt, o in self.clock_pairs if abs(o - tt) < 30.0]
        if lock and p is not None and self.adjusted_pass is not p and len(fresh) >= 5:
            off = float(max(fresh)) + self.cfg_g["tm_latency_cal_s"]
            if abs(off) > 0.2 and self.clock_correction_enabled:
                self.cmd_queue.append(("Flight.simHub.CLOCK_ADJUST", (int(round(-off * 1e6)),), f"clock offset {off:.3f}s"))
                self.last_adjust_t = t
            self.adjusted_pass = p
            self.clock_pairs.clear()

    # ------------------------------------------------------------------ uplink
    def _uplink(self, t, L, lock, delay):
        out = []
        if L.up and lock:
            self.up_credit += self.cfg_c["uplink_rate_bps"] * 0.1 / 8
            while self.cmd_queue and self.up_credit > 0:
                name, args, why = self.cmd_queue.popleft()
                if name == "RAW_PKT":             # (apid, packet bytes)
                    apid, pkt = args
                    seq = self.up_seq_apid.get(apid, 0)
                    self.up_seq_apid[apid] = (seq + 1) & 0x3FFF
                    used_seq = seq
                    frame = ccsds.tc_frame(ccsds.space_packet(apid, seq, pkt), self.tc_frame_seq)
                    args = (apid, len(pkt))
                else:
                    pkt = self.dict.encode_command(name, *args)
                    used_seq = self.up_seq
                    frame = ccsds.tc_frame(ccsds.space_packet(0, self.up_seq, pkt), self.tc_frame_seq)
                    self.up_seq = (self.up_seq + 1) & 0x3FFF
                self.tc_frame_seq = (self.tc_frame_seq + 1) & 0xFF
                self.up_credit -= len(frame)
                lost = self.rng.random() < fer_from_margin(L.ul_margin_db - self.cfg_c["implementation_margin_db"])
                self.uplink_log.append({"t": t, "cmd": name, "args": str(args), "why": why, "lost": lost,
                                        "seq": used_seq})
                if self.open_anomaly is None and self.anomalies and self.anomalies[-1].t_cmd_sent is None \
                        and self.anomalies[-1].action.startswith("SET_MODE"):
                    self.anomalies[-1].t_cmd_sent = t
                p = self.planner.current(t)
                if p is not None:
                    p.bytes_up += len(frame)
                if not lost:
                    self.in_flight_up.append((t + delay, frame))
            self.up_credit = min(self.up_credit, 800.0)
        else:
            self.up_credit = 0.0
        if L.up and lock:
            for fr in getattr(self, "raw_uplink_queue", []):
                if callable(fr):                  # builder: assigns sequence numbers at transmit time
                    fr = fr(self)
                self.uplink_log.append({"t": t, "cmd": "RAW", "args": fr[:12].hex(), "why": "fault injection",
                                        "lost": False, "seq": -1})
                self.in_flight_up.append((t + delay, fr))
            self.raw_uplink_queue = []
        keep = []
        for ta, f in self.in_flight_up:
            if ta <= t and L.up and lock:
                out.append(DeviceFrame(f))
            elif ta > t:
                keep.append((ta, f))
            # else: still propagating when the pass ended -> lost
        self.in_flight_up = keep
        return out

    def schedule_timetagged(self, cmds, why="time-tagged"):
        """cmds: list of (utc_unix_seconds, command name, args). Builds an ABSOLUTE-time sequence,
        queues its file uplink and a CS_RUN for the next contact. Execution times are judged by the
        on-board clock (including its drift / correction state)."""
        from fdirsim.comms import sequences as S
        recs = []
        for t_unix, name, args in sorted(cmds, key=lambda c: c[0]):
            s = int(t_unix)
            recs.append((S.REC_ABSOLUTE, s, int(round((t_unix - s) * 1e6)), self.dict.encode_command(name, *args)))
        data = S.build_sequence(recs)
        self.tt_count += 1
        dest = f"seq/tt_{self.tt_count}.bin"
        for pkt in S.file_uplink_packets(data, dest):
            self.cmd_queue.append(("RAW_PKT", (S.PKT_FILE, pkt), f"{why}: file uplink {dest}"))
        # ops practice: start the sequence only after the file's receipt is confirmed in telemetry
        self.awaiting.append({"event": "FileReceived", "contains": dest,
                              "then": ("Flight.cmdSeq.CS_RUN", (dest, "NO_BLOCK"), why)})
        return dest

    def inject_raw_uplink(self, frame: bytes):
        """Test / fault hook: transmit an arbitrary (possibly malformed) TC frame at the next contact."""
        self.raw_uplink_queue = getattr(self, "raw_uplink_queue", []) + [frame]

    # ------------------------------------------------------------------ wiring from Simulation
    def bind(self, world):
        """Give the channel access to Basilisk geometry (physics, not FSW information)."""
        self._world = world
        self._access = {}
        for st, gl in zip(world.ground["stations"], world.stations):
            self._access[st["name"]] = (lambda g=gl: g.accessOutMsgs[0].read())
        self._gl = {st["name"]: gl for st, gl in zip(world.ground["stations"], world.stations)}

    def _station_r_N(self, name):
        s = self._gl[name].currentGroundStateOutMsg.read()
        return np.array(s.r_LN_N)

    def finish(self, out_dir):
        pd.DataFrame([p.__dict__ for p in self.planner.passes]).to_parquet(out_dir / "contacts.parquet")
        pd.DataFrame(self.link_log).to_parquet(out_dir / "link.parquet")
        if self.ground_events:
            pd.DataFrame(self.ground_events).to_parquet(out_dir / "ground_events.parquet")
        if self.uplink_log:
            pd.DataFrame(self.uplink_log).to_parquet(out_dir / "uplink.parquet")
        pd.DataFrame([a.__dict__ for a in self.anomalies]).to_parquet(out_dir / "operator.parquet")
        if self.clock_log:
            pd.DataFrame(self.clock_log).to_parquet(out_dir / "clock_corr.parquet")
        g = {k: v for k, v in self.stats.__dict__.items() if not k.startswith("_")}
        g["tlm_channels_seen"] = len(self.tlm_latest)
        import json
        (out_dir / "ground_stats.json").write_text(json.dumps(g, indent=1, default=str))
