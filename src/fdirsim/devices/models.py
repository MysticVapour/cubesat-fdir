"""Sensor and actuator device models -> raw DeviceFrames.

These are the ONLY classes allowed to read ground truth and produce bytes for
flight software. Each sensor has its own update rate (sample-and-hold on the
FSW side via frame `age`), noise/bias/quantisation model, and a `faults`
dict the fault injector writes to. Frame layouts are documented in
docs/DEVICE_FRAMES.md and decoded in fsw/Components/Devices.

Custom vs native: Basilisk has equivalent magnetometer and coarse-sun-sensor
modules; custom versions are used so every sensor shares one timing/fault
framework and one RNG tree. The gyro and star tracker are custom because
Basilisk's IMU lumps rate noise into a single bounded random walk and its star
tracker has no exclusion-angle or rate-limit logic.
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field

import numpy as np
from Basilisk.utilities import RigidBodyKinematics as rbk

from fdirsim.bridge.protocol import Dev, DeviceFrame

D2R = math.pi / 180


def _cl(x):
    return -1.0 if x < -1.0 else (1.0 if x > 1.0 else float(x))
ARCSEC = D2R / 3600


@dataclass
class Truth:
    """Ground-truth snapshot for one FSW tick. Never passed to flight software."""
    t: float
    tick: int
    r_N: np.ndarray
    v_N: np.ndarray
    sigma_BN: np.ndarray
    omega_BN_B: np.ndarray
    dcm_BN: np.ndarray
    sun_N: np.ndarray          # Sun position (m, Earth-centred)
    moon_N: np.ndarray
    shadow: float
    b_N: np.ndarray            # magnetic field (T)
    wheel_speeds: np.ndarray   # rad/s
    dcm_PN: np.ndarray         # inertial -> Earth-fixed
    temps_c: dict = field(default_factory=dict)
    v_batt: float = 0.0
    i_batt: float = 0.0
    panel_i: list = field(default_factory=list)
    mtq_cmd: np.ndarray = field(default_factory=lambda: np.zeros(3))
    switches: dict = field(default_factory=dict)
    uvlo: bool = False

    @property
    def sun_hat_B(self):
        s = self.sun_N - self.r_N
        return self.dcm_BN @ (s / np.linalg.norm(s))

    @property
    def nadir_B(self):
        return self.dcm_BN @ (-self.r_N / np.linalg.norm(self.r_N))


class Device:
    dev_id: int
    rate_hz: float = 10.0

    def __init__(self, cfg: dict, rng: np.random.Generator, fsw_hz: float):
        self.cfg = cfg
        self.rng = rng
        self.period = max(1, int(round(fsw_hz / self.rate_hz)))
        self.seq = 0
        self.faults: dict = {}
        self.powered = True

    def due(self, tick: int) -> bool:
        return tick % self.period == 0

    def frame(self, payload: bytes) -> DeviceFrame:
        self.seq = (self.seq + 1) & 0xFF
        return DeviceFrame(bytes([self.seq]) + payload)

    def sample(self, tr: Truth) -> DeviceFrame | None:
        raise NotImplementedError

    # common fault semantics
    def _dropped(self) -> bool:
        return (not self.powered) or self.faults.get("dropout", False) or self.faults.get("failed", False)


# ----------------------------------------------------------------------------- gyro
class Gyro(Device):
    """Farrenkopf model: w_meas = (1+k) w + b + n_arw,  b' = n_rrw (bounded), quantised, saturated."""
    dev_id = Dev.GYRO

    def __init__(self, cfg, rng, fsw_hz):
        self.rate_hz = cfg["rate_hz"]
        super().__init__(cfg, rng, fsw_hz)
        dt = self.period / fsw_hz
        self.dt = dt
        self.sig_arw = cfg["arw_deg_rt_hr"] / 60.0 * D2R / math.sqrt(dt)          # rad/s per sample
        self.sig_rrw = cfg["bias_walk_deg_hr_rt_hr"] / 3600.0 * D2R / 60.0 * math.sqrt(dt)  # rad/s per sample
        self.bias = np.array(cfg["bias_init_deg_hr"]) / 3600.0 * D2R
        self.bound = cfg["bias_bound_deg_hr"] / 3600.0 * D2R
        self.lsb = cfg["lsb_deg_s"] * D2R
        self.max = cfg["max_deg_s"] * D2R
        self.last = np.zeros(3, dtype=np.int32)
        self.matrix = np.array(cfg["matrix"]) if "matrix" in cfg else None   # model error: scale and mounting

    def sample(self, tr):
        self.bias = np.clip(self.bias + self.sig_rrw * self.rng.normal(size=3), -self.bound, self.bound)
        if self._dropped():
            return None
        rate = tr.omega_BN_B if self.matrix is None else self.matrix @ tr.omega_BN_B
        w = rate * (1.0 + self.faults.get("scale_error", 0.0))
        w = w + self.bias + np.asarray(self.faults.get("bias_jump", np.zeros(3)))
        w = w + self.sig_arw * self.faults.get("noise_mult", 1.0) * self.rng.normal(size=3)
        w = np.clip(w, -self.max, self.max)
        counts = np.round(w / self.lsb).astype(np.int32)
        if self.faults.get("stuck", False):
            counts = self.last
        self.last = counts
        status = 1
        return self.frame(struct.pack("<B3i", status, *counts))


# ----------------------------------------------------------------------------- star tracker
ST_NONE, ST_VALID, ST_ACQ, ST_SUN, ST_EARTH, ST_MOON, ST_RATE = range(7)


class StarTracker(Device):
    dev_id = Dev.STAR_TRACKER

    def __init__(self, cfg, rng, fsw_hz, r_earth=6378137.0, r_moon=1737400.0):
        self.rate_hz = cfg["rate_hz"]
        super().__init__(cfg, rng, fsw_hz)
        self.bore_B = np.array(cfg["boresight_b"], float)
        self.bore_B /= np.linalg.norm(self.bore_B)
        # sensor frame S: z_S = boresight
        x = np.cross([0, 1.0, 0], self.bore_B)
        if np.linalg.norm(x) < 1e-6:
            x = np.cross([1.0, 0, 0], self.bore_B)
        x /= np.linalg.norm(x)
        y = np.cross(self.bore_B, x)
        self.dcm_SB = np.vstack([x, y, self.bore_B])
        if "misalign_rad" in cfg:                    # model error: mounting differs from the on-board matrix
            self.dcm_SB = self.dcm_SB @ np.array(rbk.PRV2C(np.array(cfg["misalign_rad"])))
        self.sig_x = cfg["noise_cross_arcsec"] * ARCSEC
        self.sig_r = cfg["noise_roll_arcsec"] * ARCSEC
        self.excl = {"sun": cfg["sun_exclusion_deg"] * D2R, "earth": cfg["earth_exclusion_deg"] * D2R,
                     "moon": cfg["moon_exclusion_deg"] * D2R}
        self.max_rate = cfg["max_rate_deg_s"] * D2R
        self.reacq = cfg["reacq_s"]
        self.r_earth, self.r_moon = r_earth, r_moon
        self.good_since = None   # time geometry became good
        self.last_out = None        # (status, q) of the last frame emitted, for the 'frozen' fault

    def geometry_status(self, tr):
        bore_N = tr.dcm_BN.T @ self.bore_B
        r = tr.r_N
        sun = tr.sun_N - r
        if math.acos(_cl(bore_N @ sun / np.linalg.norm(sun))) < self.excl["sun"]:
            return ST_SUN
        e = -r
        rho_e = math.asin(min(1.0, self.r_earth / np.linalg.norm(e)))
        if math.acos(_cl(bore_N @ e / np.linalg.norm(e))) - rho_e < self.excl["earth"]:
            return ST_EARTH
        m = tr.moon_N - r
        rho_m = math.asin(min(1.0, self.r_moon / np.linalg.norm(m)))
        if math.acos(_cl(bore_N @ m / np.linalg.norm(m))) - rho_m < self.excl["moon"]:
            return ST_MOON
        w_cross = tr.omega_BN_B - (tr.omega_BN_B @ self.bore_B) * self.bore_B
        if np.linalg.norm(w_cross) > self.max_rate or np.linalg.norm(tr.omega_BN_B) > 2 * self.max_rate:
            return ST_RATE
        return ST_VALID

    def sample(self, tr):
        if self._dropped():
            self.good_since = None
            return None
        st = self.geometry_status(tr)
        if self.faults.get("blinded", False):
            st = ST_SUN
        if st != ST_VALID:
            self.good_since = None
        else:
            if self.good_since is None:
                self.good_since = tr.t
            if tr.t - self.good_since < self.reacq:
                st = ST_ACQ
        q = np.array([0.0, 0.0, 0.0, 1.0])
        if st == ST_VALID:
            dcm_SN = self.dcm_SB @ tr.dcm_BN
            sig = self.faults.get("noise_mult", 1.0)
            err = np.array([self.sig_x * self.rng.normal(), self.sig_x * self.rng.normal(), self.sig_r * self.rng.normal()]) * sig
            err = err + np.asarray(self.faults.get("misalign_rad", np.zeros(3)))
            dcm_err = np.array(rbk.PRV2C(err)) if np.linalg.norm(err) > 0 else np.eye(3)
            ep = rbk.C2EP(dcm_err @ dcm_SN)          # [q0 (scalar), q1, q2, q3]
            q = np.array([ep[1], ep[2], ep[3], ep[0]])
            if q[3] < 0:
                q = -q
        # hung tracker: repeats its last emitted output (status and quaternion) with fresh time tags.
        # If it froze while reporting "no solution", it keeps reporting "no solution" (D26).
        if self.faults.get("frozen", False) and self.last_out is not None:
            st, q = self.last_out
        self.last_out = (st, q)
        qi = np.round(q * 2147483647).astype(np.int64).clip(-2147483647, 2147483647).astype(np.int32)
        t_ms = int(tr.t * 1000) & 0xFFFFFFFF
        return self.frame(struct.pack("<B4iI", st, *qi, t_ms))


# ----------------------------------------------------------------------------- sun sensors
class SunSensors(Device):
    """Six cosine heads on the body faces, 12-bit, with Earth-albedo contamination."""
    dev_id = Dev.CSS

    def __init__(self, cfg, rng, fsw_hz, albedo=0.30, r_earth=6378137.0):
        self.rate_hz = cfg["rate_hz"]
        super().__init__(cfg, rng, fsw_hz)
        self.heads = np.array(cfg["heads"], float)
        self.gain = cfg.get("gain")                  # model error: per-head gain
        self.cos_fov = math.cos(cfg["fov_half_deg"] * D2R)
        self.noise = cfg["noise_frac"]
        self.max_c = cfg["max_counts"]
        self.albedo = albedo * cfg["albedo_gain"]
        self.r_earth = r_earth

    def sample(self, tr):
        if self._dropped():
            return None
        s = tr.sun_hat_B
        nadir = tr.nadir_B
        r = np.linalg.norm(tr.r_N)
        vf = (self.r_earth / r) ** 2
        sun_zen_cos = max(0.0, float(-nadir @ s))   # sunlit fraction proxy at sub-satellite point
        out = []
        for i, n in enumerate(self.heads):
            c = float(n @ s)
            direct = c * tr.shadow if c > self.cos_fov else 0.0
            alb = self.albedo * vf * max(0.0, float(n @ nadir)) * sun_zen_cos
            x = (direct + alb) * (1 + self.noise * self.rng.normal())
            x *= self.faults.get(f"gain{i}", 1.0)
            if self.gain is not None:
                x *= self.gain[i]
            if self.faults.get(f"failed{i}", False):
                x = 0.0
            out.append(min(max(int(round(x * self.max_c)), 0), self.max_c))
        return self.frame(struct.pack("<6H", *out))


# ----------------------------------------------------------------------------- magnetometer
class Magnetometer(Device):
    dev_id = Dev.MAG

    def __init__(self, cfg, rng, fsw_hz):
        self.rate_hz = cfg["rate_hz"]
        super().__init__(cfg, rng, fsw_hz)
        self.noise = cfg["noise_nT"] * 1e-9
        self.bias = np.array(cfg["bias_nT"]) * 1e-9
        self.matrix = np.array(cfg["matrix"]) if "matrix" in cfg else None   # model error: scale and mounting
        self.lsb = cfg["lsb_nT"] * 1e-9
        self.max = cfg["max_nT"] * 1e-9
        self.k_mtq = cfg["mtq_coupling_nT_per_am2"] * 1e-9

    def sample(self, tr):
        if self._dropped():
            return None
        b = tr.dcm_BN @ tr.b_N
        if self.matrix is not None:
            b = self.matrix @ b
        b = b + self.bias + self.k_mtq * tr.mtq_cmd + self.noise * self.rng.normal(size=3)
        b = b + np.asarray(self.faults.get("offset_T", np.zeros(3)))
        b = np.clip(b, -self.max, self.max)
        c = np.round(b / self.lsb).astype(np.int32)
        if "stuck_counts" in self.faults:
            c = np.asarray(self.faults["stuck_counts"], dtype=np.int32)
        return self.frame(struct.pack("<3i", *c))


# ----------------------------------------------------------------------------- RW tachometers
class RwTach(Device):
    dev_id = Dev.RW_TACH

    def __init__(self, cfg, rng, fsw_hz, n=4):
        self.rate_hz = 10
        super().__init__(cfg, rng, fsw_hz)
        self.q = cfg["tach_quantization_rpm"]
        self.n = n

    def sample(self, tr):
        if self._dropped():
            return None
        rpm = tr.wheel_speeds * 60 / (2 * math.pi)
        c = np.round(rpm / self.q).astype(np.int32)
        status = 0
        for k in range(self.n):
            if self.faults.get(f"failed{k}", False):
                status |= 1 << k
                c[k] = 0
        return self.frame(struct.pack("<4iB", *c[:4], status))


# ----------------------------------------------------------------------------- EPS housekeeping
class EpsSensors(Device):
    dev_id = Dev.EPS

    def __init__(self, cfg, rng, fsw_hz):
        self.rate_hz = cfg["rate_hz"]
        super().__init__(cfg, rng, fsw_hz)
        self.full = 2 ** cfg["adc_bits"] - 1
        self.vfs = cfg["v_full_scale"]
        self.ifs = cfg["i_full_scale_a"]
        self.noise = cfg["noise_lsb"]

    def _adc(self, x, fs, bipolar=False):
        if bipolar:
            v = (x / fs * 0.5 + 0.5) * self.full
        else:
            v = x / fs * self.full
        return min(max(int(round(v + self.noise * self.rng.normal())), 0), self.full)

    def sample(self, tr):
        if self._dropped():
            return None
        pan = (list(tr.panel_i) + [0, 0, 0])[:3]
        sw = tr.switches
        bits = (int(sw.get("payload", 0)) | int(sw.get("tx", 0)) << 1 | int(sw.get("heater_battery", 0)) << 2
                | int(sw.get("star_tracker", 1)) << 3)
        return self.frame(struct.pack("<HH3HH", self._adc(tr.v_batt, self.vfs), self._adc(tr.i_batt, self.ifs, True),
                                      *[self._adc(p, self.ifs) for p in pan], bits))


class ThermalSensors(Device):
    dev_id = Dev.THERMAL

    def __init__(self, cfg, rng, fsw_hz):
        self.rate_hz = cfg["rate_hz"]
        super().__init__(cfg, rng, fsw_hz)
        self.nodes = cfg["nodes"]
        self.noise, self.lsb = cfg["noise_c"], cfg["lsb_c"]

    def sample(self, tr):
        if self._dropped():
            return None
        vals = []
        for n in self.nodes:
            t = tr.temps_c.get(n, 0.0) + self.noise * self.rng.normal() + self.faults.get(f"offset_{n}", 0.0)
            vals.append(min(max(int(round(t / self.lsb)), -32768), 32767))
        return self.frame(struct.pack(f"<{len(vals)}h", *vals))


class Gps(Device):
    dev_id = Dev.GPS

    def __init__(self, cfg, rng, fsw_hz):
        self.rate_hz = cfg["rate_hz"]
        super().__init__(cfg, rng, fsw_hz)
        self.sp, self.sv = cfg["pos_noise_m"], cfg["vel_noise_m_s"]

    def sample(self, tr):
        if self._dropped():
            return None
        r_P = tr.dcm_PN @ tr.r_N
        # Earth-fixed velocity: v_P = C (v_N - w x r_N)
        w = np.array([0, 0, 7.2921150e-5])
        v_P = tr.dcm_PN @ (tr.v_N - np.cross(w, tr.r_N))
        r_P = r_P + self.sp * self.rng.normal(size=3)
        v_P = v_P + self.sv * self.rng.normal(size=3)
        fix = 0 if self.faults.get("no_fix", False) else 1
        return self.frame(struct.pack("<B3i3i", fix, *np.round(r_P).astype(np.int32),
                                      *np.round(v_P * 1000).astype(np.int32)))


# ----------------------------------------------------------------------------- radiation environment
def seu_event(region: int, byte_offset: int, bit: int) -> DeviceFrame:
    """A single-event upset is a physical event at the OBC: one bit of RAM flips.
    The FSW-side SimHub applies it to a registered memory region (no software path)."""
    return DeviceFrame(struct.pack("<HIB", region, byte_offset, bit))


# ----------------------------------------------------------------------------- payload
class Payload(Device):
    """Imager: produces science data volume while powered and the ground below is sunlit."""
    dev_id = Dev.PAYLOAD
    rate_hz = 1

    def __init__(self, cfg, rng, fsw_hz):
        super().__init__(cfg, rng, fsw_hz)
        self.bps = cfg["payload_rate_bps"]
        self.dt = self.period / fsw_hz
        self.total = 0

    def sample(self, tr):
        imaging = bool(tr.switches.get("payload", False)) and tr.shadow > 0.5 and not self.faults.get("failed", False)
        b = int(self.bps * self.dt / 8) if imaging else 0
        self.total += b
        return self.frame(struct.pack("<BI", int(imaging), b))


# ----------------------------------------------------------------------------- actuators
SWITCH_BITS = {"payload": 0, "tx": 1, "heater_battery": 2, "star_tracker": 3}


class Actuators:
    """Decode FSW command frames into physical inputs, applying hardware limits and faults."""

    def __init__(self, craft: dict, n_rw: int = 4):
        rw = craft["adcs"]["rw"]
        self.n_rw = n_rw
        self.rw_gain = 1.0 + np.array(rw["error"]["torque_gain"]) if "error" in rw else None   # model errors
        self.mtq_gain = 1.0 + np.array(craft["adcs"]["mtq"]["gain_error"]) if "gain_error" in craft["adcs"]["mtq"] else None
        self.u_max = 0.004   # BCT RWP015 preset (Basilisk) -- also enforced inside Basilisk
        self.mtq_max = craft["adcs"]["mtq"]["max_dipole_am2"]
        self.mtq_q = craft["adcs"]["mtq"]["quantization_am2"]
        self.rw_torque = np.zeros(n_rw)
        self.mtq = np.zeros(3)
        # EPS power-on defaults after boot: star tracker on, payload/tx/heater off
        self.switches = {"payload": False, "tx": False, "heater_battery": False, "star_tracker": True}
        self.faults: dict = {}

    def apply(self, actuators: dict[int, bytes]):
        if Dev.RW_CMD in actuators:
            tau = np.array(struct.unpack("<4i", actuators[Dev.RW_CMD][:16])) * 1e-7
            self.rw_torque = np.clip(tau[: self.n_rw], -self.u_max, self.u_max)
            if self.rw_gain is not None:
                self.rw_torque = self.rw_torque * self.rw_gain
        if Dev.MTQ_CMD in actuators:
            m = np.array(struct.unpack("<3h", actuators[Dev.MTQ_CMD][:6])) / 32767.0 * self.mtq_max
            self.mtq = np.round(m / self.mtq_q) * self.mtq_q
            if self.mtq_gain is not None:
                self.mtq = self.mtq * self.mtq_gain
        if Dev.SWITCHES in actuators:
            bits = struct.unpack("<H", actuators[Dev.SWITCHES][:2])[0]
            for k, b in SWITCH_BITS.items():
                self.switches[k] = bool(bits >> b & 1)
        self.enforce_faults()

    def enforce_faults(self):
        """Hardware faults override commands whether or not the OBC is running (called every tick)."""
        for k in range(self.n_rw):
            if self.faults.get(f"rw_failed{k}", False):
                self.rw_torque[k] = 0.0
        if "heater_stuck" in self.faults:
            self.switches["heater_battery"] = bool(self.faults["heater_stuck"])
        if self.faults.get("tx_stuck_off", False):
            self.switches["tx"] = False

    def safe_off(self):
        """OBC unpowered / resetting: drivers hold outputs at zero; EPS switches return to defaults."""
        self.rw_torque[:] = 0.0
        self.mtq[:] = 0.0
        self.switches.update({"payload": False, "tx": False, "heater_battery": False, "star_tracker": True})
