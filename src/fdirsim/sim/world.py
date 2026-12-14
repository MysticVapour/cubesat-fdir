"""Truth world: Basilisk orbit/attitude/environment for a 6U CubeSat.

Everything here is *ground truth*. Nothing in this module may be handed to
flight software directly; only device models (fdirsim.devices) read it.

Native Basilisk modules used: spacecraft hub, spherical-harmonic gravity
(GGM03S), Sun/Moon third body via SPICE (DE430), NRLMSISE-00 atmosphere,
faceted drag, faceted SRP, eclipse, WMM2025 magnetic field, gravity
gradient, reaction wheels, magnetorquer effector, external torque (used for
residual dipole), ground locations. Custom code: geometry/inertia, SSO
initialisation, residual dipole torque computation.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from datetime import datetime, timezone

import numpy as np
from Basilisk.architecture import messaging
from Basilisk.simulation import (GravityGradientEffector, MtbEffector, eclipse, extForceTorque,
                                 facetDragDynamicEffector, facetSRPDynamicEffector, groundLocation,
                                 magneticFieldWMM, msisAtmosphere, reactionWheelStateEffector,
                                 spacecraft)
from Basilisk.utilities import (RigidBodyKinematics as rbk, SimulationBaseClass, macros,
                                orbitalMotion, simIncludeGravBody, simIncludeRW)
from Basilisk.utilities.supportDataTools.dataFetcher import fetch_support_data

R_EARTH = orbitalMotion.REQ_EARTH * 1e3        # m
MU_EARTH = orbitalMotion.MU_EARTH * 1e9        # m^3/s^2
J2_EARTH = orbitalMotion.J2_EARTH
NS = 1_000_000_000


def parse_epoch(epoch_utc: str) -> datetime:
    return datetime.fromisoformat(epoch_utc.replace("Z", "+00:00")).astimezone(timezone.utc)


def spice_epoch_str(dt: datetime) -> str:
    return dt.strftime("%Y %b %d %H:%M:%S.%f")[:-3] + " (UTC)"


# --------------------------------------------------------------------------- geometry
def box_inertia(m, dx, dy, dz):
    return np.diag([m * (dy**2 + dz**2) / 12, m * (dx**2 + dz**2) / 12, m * (dx**2 + dy**2) / 12])


def wing_layout(dims):
    """Two deployed wings in the y = +dy/2 plane, hinged at the +-x edges.

    Returns list of (center_B, size_xz) for wing 1 (+x) and wing 2 (-x).
    """
    dx, dy, dz = dims
    return [(np.array([+dx, dy / 2, 0.0]), (dx, dz)), (np.array([-dx, dy / 2, 0.0]), (dx, dz))]


def mass_properties(craft: dict):
    st = craft["structure"]
    dims = st["dims_m"]
    m_tot = st["mass_kg"]
    m_wing = craft["thermal"]["nodes"]["wing1"]["mass"]
    m_body = m_tot - 2 * m_wing
    I = box_inertia(m_body, *dims)
    for c, (sx, sz) in wing_layout(dims):
        Ic = box_inertia(m_wing, sx, 0.002, sz)
        I = I + Ic + m_wing * (np.dot(c, c) * np.eye(3) - np.outer(c, c))
    if "stretch" in st:                          # model error: real mass distribution differs from the design
        from fdirsim.sim.model_error import perturb_inertia
        I = perturb_inertia(I, np.array(st["stretch"]))
    # (wing offsets are symmetric in x so the CM shift is only in y; ignored vs cm_offset)
    return m_tot, I, np.array(st["cm_offset_m"])


def facet_centers(craft: dict) -> dict[str, np.ndarray]:
    dx, dy, dz = craft["structure"]["dims_m"]
    c = {"px": [dx / 2, 0, 0], "mx": [-dx / 2, 0, 0], "py": [0, dy / 2, 0], "my": [0, -dy / 2, 0],
         "pz": [0, 0, dz / 2], "mz": [0, 0, -dz / 2]}
    w = wing_layout((dx, dy, dz))
    c.update(wing1_front=w[0][0], wing1_back=w[0][0], wing2_front=w[1][0], wing2_back=w[1][0])
    return {k: np.array(v, float) for k, v in c.items()}


def wgs84_ecef(lat_deg, lon_deg, alt_m):
    a, f = 6378137.0, 1 / 298.257223563
    e2 = f * (2 - f)
    la, lo = math.radians(lat_deg), math.radians(lon_deg)
    n = a / math.sqrt(1 - e2 * math.sin(la) ** 2)
    return np.array([(n + alt_m) * math.cos(la) * math.cos(lo), (n + alt_m) * math.cos(la) * math.sin(lo),
                     (n * (1 - e2) + alt_m) * math.sin(la)])


# --------------------------------------------------------------------------- orbit init
def sun_ra_dec(dt: datetime):
    """Low-precision solar RA/Dec (Astronomical Almanac formula, ~0.01 deg). Used only for LTAN."""
    jd = dt.timestamp() / 86400.0 + 2440587.5
    n = jd - 2451545.0
    L = math.radians((280.460 + 0.9856474 * n) % 360)
    g = math.radians((357.528 + 0.9856003 * n) % 360)
    lam = L + math.radians(1.915) * math.sin(g) + math.radians(0.020) * math.sin(2 * g)
    eps = math.radians(23.439 - 4e-7 * n)
    ra = math.atan2(math.cos(eps) * math.sin(lam), math.cos(lam))
    dec = math.asin(math.sin(eps) * math.sin(lam))
    return ra % (2 * math.pi), dec


def sso_inclination(a_m: float, e: float = 0.0) -> float:
    """Inclination giving J2 nodal precession equal to the Sun's mean motion."""
    omega_sun = 2 * math.pi / (365.2422 * 86400)
    n = math.sqrt(MU_EARTH / a_m**3)
    p = a_m * (1 - e * e)
    cos_i = -omega_sun / (1.5 * n * J2_EARTH * (R_EARTH / p) ** 2)
    return math.acos(cos_i)


def initial_rv(orbit, epoch: datetime):
    """Return (r_N, v_N) in metres for the scenario orbit (Earth-centred J2000)."""
    if orbit.kind == "keplerian":
        oe = orbitalMotion.ClassicElements()
        oe.a, oe.e = orbit.sma_km * 1e3, orbit.ecc
        oe.i, oe.Omega = math.radians(orbit.inc_deg), math.radians(orbit.raan_deg)
        oe.omega, oe.f = math.radians(orbit.argp_deg), math.radians(orbit.ta_deg)
    elif orbit.kind == "sso":
        a = R_EARTH + orbit.altitude_km * 1e3
        ra_sun, _ = sun_ra_dec(epoch)
        oe = orbitalMotion.ClassicElements()
        oe.a, oe.e, oe.i = a, orbit.ecc, sso_inclination(a, orbit.ecc)
        oe.Omega = (ra_sun + math.radians(15.0 * (orbit.ltan_h - 12.0))) % (2 * math.pi)
        oe.omega, oe.f = math.radians(orbit.argp_deg), math.radians(orbit.ta_deg)
    elif orbit.kind == "tle":
        from fdirsim.sim.tle import tle_state_gcrs
        return tle_state_gcrs(orbit.tle_file, epoch)
    else:
        raise ValueError(orbit.kind)
    r, v = orbitalMotion.elem2rv(MU_EARTH, oe)
    return np.array(r), np.array(v)


# --------------------------------------------------------------------------- world
@dataclass
class WorldMsgs:
    """Handles to Basilisk messages the rest of the sim reads/writes."""
    rw_cmd: object
    mtb_cmd: object
    ext_torque: object


class World:
    def __init__(self, scenario, craft: dict, ground: dict, seeds, *, drag_override_b=None,
                 with_attitude_effectors: bool = True):
        self.sc, self.craft, self.ground, self.seeds = scenario, craft, ground, seeds
        self.epoch = parse_epoch(scenario.epoch_utc)
        self.dyn_dt_ns = int(round(NS / scenario.rates.dyn_hz))
        self.sim = SimulationBaseClass.SimBaseClass()
        self.sim.SetProgressBar(False)
        proc = self.sim.CreateNewProcess("proc")
        proc.addTask(self.sim.CreateNewTask("dyn", self.dyn_dt_ns))
        proc.addTask(self.sim.CreateNewTask("env1hz", NS))
        self._build(drag_override_b, with_attitude_effectors)

    # ---------------------------------------------------------------- build
    def _add(self, task, model, prio=None):
        if prio is None:
            self.sim.AddModelToTask(task, model)
        else:
            self.sim.AddModelToTask(task, model, prio)

    def _build(self, drag_override_b, with_att):
        craft = self.craft
        sc = spacecraft.Spacecraft()
        sc.ModelTag = "sat"
        m, I, cm = mass_properties(craft)
        sc.hub.mHub = m
        sc.hub.r_BcB_B = cm.reshape(3, 1).tolist()
        sc.hub.IHubPntBc_B = I.tolist()
        r, v = initial_rv(self.sc.orbit, self.epoch)
        sc.hub.r_CN_NInit = r.reshape(3, 1).tolist()
        sc.hub.v_CN_NInit = v.reshape(3, 1).tolist()
        sc.hub.sigma_BNInit = np.array(self.sc.initial.sigma_BN).reshape(3, 1).tolist()
        sc.hub.omega_BN_BInit = self._initial_rate().reshape(3, 1).tolist()
        self.scObject = sc
        self.mass, self.inertia = m, I

        # gravity: Earth SH (GGM03S deg/order 8), Sun & Moon point masses via SPICE, Earth-centred
        gf = simIncludeGravBody.gravBodyFactory()
        earth = gf.createEarth()
        earth.isCentralBody = True
        earth.useSphericalHarmonicsGravityModel(str(fetch_support_data("supportData/LocalGravData/GGM03S.txt")), 8)
        gf.createSun()
        gf.createMoon()
        gf.createSpiceInterface(time=spice_epoch_str(self.epoch), epochInMsg=True)
        gf.spiceObject.zeroBase = "Earth"
        gf.addBodiesTo(sc)
        self.gf = gf
        self._add("dyn", gf.spiceObject, 200)
        self._add("dyn", sc, 100)
        self.earth_msg = gf.spiceObject.planetStateOutMsgs[0]
        self.sun_msg = gf.spiceObject.planetStateOutMsgs[1]
        self.moon_msg = gf.spiceObject.planetStateOutMsgs[2]

        # eclipse
        ec = eclipse.Eclipse()
        ec.addSpacecraftToModel(sc.scStateOutMsg)
        ec.addPlanetToModel(self.earth_msg)
        ec.sunInMsg.subscribeTo(self.sun_msg)
        self._add("dyn", ec, 90)
        self.eclipse = ec

        # atmosphere: NRLMSISE-00 with constant space weather (F10.7 = 150, Ap = 15) [ASSUMED]
        atm = msisAtmosphere.MsisAtmosphere()
        atm.ModelTag = "msis"
        atm.planetRadius = R_EARTH
        atm.envMinReach = -1.0
        atm.envMaxReach = -1.0
        atm.epochInMsg.subscribeTo(gf.epochMsg)
        atm.planetPosInMsg.subscribeTo(self.earth_msg)
        atm.addSpacecraftToModel(sc.scStateOutMsg)
        self._sw_msgs = []
        for i in range(23):
            p = messaging.SwDataMsgPayload()
            p.dataValue = 15.0 if i < 21 else 150.0
            msg = messaging.SwDataMsg().write(p)
            self._sw_msgs.append(msg)
            atm.swDataInMsgs[i].subscribeTo(msg)
        self._add("dyn", atm, 95)
        self.atmo = atm

        # faceted drag + SRP
        centers = facet_centers(craft)
        drag = facetDragDynamicEffector.FacetDragDynamicEffector()
        drag.ModelTag = "drag"
        srp = facetSRPDynamicEffector.FacetSRPDynamicEffector()
        srp.ModelTag = "srp"
        facets = craft["structure"]["facets"]
        srp.setNumFacets(len(facets))
        srp.setNumArticulatedFacets(0)
        cd = craft["structure"]["drag_cd"]
        if drag_override_b is not None:
            # used by gate (a): match a TLE's ballistic coefficient B = Cd*A/m via a single
            # ram-facing "sphere-equivalent" facet set; scale Cd so that mean Cd*A/m == B
            mean_area = sum(f["area"] for f in facets) / 4.0
            cd = drag_override_b * m / mean_area
        for f in facets:
            n = np.array(f["normal"], float)
            drag.addFacet(f["area"], cd, n.tolist(), centers[f["name"]].tolist())
            rot = np.cross(n, [0, 0, 1.0]) if abs(n[2]) < 0.9 else np.cross(n, [1.0, 0, 0])
            rot /= np.linalg.norm(rot)
            srp.addFacet(f["area"], np.eye(3).tolist(), n.tolist(), rot.tolist(),
                         centers[f["name"]].tolist(), craft["structure"]["srp"]["diff"],
                         craft["structure"]["srp"]["spec"])
        drag.atmoDensInMsg.subscribeTo(atm.envOutMsgs[0])
        srp.sunInMsg.subscribeTo(self.sun_msg)
        srp.sunEclipseInMsg.subscribeTo(ec.eclipseOutMsgs[0])
        sc.addDynamicEffector(drag)
        sc.addDynamicEffector(srp)
        self._add("dyn", drag)
        self._add("dyn", srp)
        self.drag, self.srp = drag, srp

        # magnetic field (WMM2025)
        mag = magneticFieldWMM.MagneticFieldWMM()
        mag.ModelTag = "wmm"
        mag.configureWMMFile(str(fetch_support_data("supportData/MagneticField/WMM2025.COF")))
        e = self.epoch
        doy = e.timetuple().tm_yday - 1 + (e.hour + e.minute / 60 + e.second / 3600) / 24
        mag.epochDateFractionalYear = e.year + doy / 365.25
        mag.planetPosInMsg.subscribeTo(self.earth_msg)
        mag.addSpacecraftToModel(sc.scStateOutMsg)
        self._add("dyn", mag, 95)
        self.magfield = mag

        # gravity gradient torque
        gg = GravityGradientEffector.GravityGradientEffector()
        gg.ModelTag = "gg"
        gg.addPlanetName(earth.planetName)
        sc.addDynamicEffector(gg)
        self._add("dyn", gg)

        # external torque: residual magnetic dipole m x B (command written each FSW tick)
        ext = extForceTorque.ExtForceTorque()
        ext.ModelTag = "residualDipole"
        self.ext_torque_msg = messaging.CmdTorqueBodyMsg()
        ext.cmdTorqueInMsg.subscribeTo(self.ext_torque_msg)
        sc.addDynamicEffector(ext)
        self._add("dyn", ext)
        self.ext_torque_msg.write(messaging.CmdTorqueBodyMsgPayload())

        # reaction wheels: 4 x BCT RWP015 in a pyramid
        rwcfg = craft["adcs"]["rw"]
        rwf = simIncludeRW.rwFactory()
        s3 = 1 / math.sqrt(3)
        axes = [[s3, s3, s3], [-s3, s3, s3], [-s3, -s3, s3], [s3, -s3, s3]][: rwcfg["count"]]
        err = rwcfg.get("error")
        if err:
            for k, (a, b) in enumerate(err["axis_tilt_rad"]):
                g = np.array(axes[k])
                p = np.cross(g, [0.0, 0.0, 1.0])
                p /= np.linalg.norm(p)
                g = g + a * p + b * np.cross(g, p)
                axes[k] = (g / np.linalg.norm(g)).tolist()
        w0 = self.sc.initial.wheel_speed_rpm
        self.rw_axes = np.array(axes)
        for k, g in enumerate(axes):
            ff = err["friction_factor"][k] if err else 1.0
            rw = rwf.create(rwcfg["preset"], g, Omega=w0[k], RWModel=messaging.BalancedWheels,
                            cViscous=rwcfg["viscous_nms_per_rad_s"] * ff, fCoulomb=float(rwcfg["coulomb_nm"]) * ff,
                            # BUG found 2026-12-13: without this flag Basilisk silently sets fCoulomb to 0.
                            useRWfriction=bool(rwcfg.get("coulomb_active", False)),
                            label=f"RW{k + 1}")
            if err:
                rw.Js *= 1.0 + err["inertia"][k]
                rw.Jt = rw.Jg = 0.5 * rw.Js
        rwse = reactionWheelStateEffector.ReactionWheelStateEffector()
        rwse.ModelTag = "rws"
        rwf.addToSpacecraft("rws", rwse, sc)
        self.rw_cmd_msg = messaging.ArrayMotorTorqueMsg()
        rwse.rwMotorCmdInMsg.subscribeTo(self.rw_cmd_msg)
        self.rw_cmd_msg.write(messaging.ArrayMotorTorqueMsgPayload())
        self._add("dyn", rwse, 101)
        self.rwf, self.rws = rwf, rwse
        self.rw_list = rwf.rwList  # OrderedDict label -> RWConfig (fault injection edits these)

        # magnetorquers (3 orthogonal rods)
        mtb = MtbEffector.MtbEffector()
        mtb.ModelTag = "mtb"
        mp = messaging.MTBArrayConfigMsgPayload()
        mp.numMTB = 3
        mp.GtMatrix_B = np.eye(3).flatten().tolist()
        mp.maxMtbDipoles = [craft["adcs"]["mtq"]["max_dipole_am2"]] * 3
        self.mtb_params_msg = messaging.MTBArrayConfigMsg().write(mp)
        mtb.mtbParamsInMsg.subscribeTo(self.mtb_params_msg)
        self.mtb_cmd_msg = messaging.MTBCmdMsg()
        self.mtb_cmd_msg.write(messaging.MTBCmdMsgPayload())
        mtb.mtbCmdInMsg.subscribeTo(self.mtb_cmd_msg)
        mtb.magInMsg.subscribeTo(mag.envOutMsgs[0])
        sc.addDynamicEffector(mtb)
        self._add("dyn", mtb)
        self.mtb = mtb

        # ground stations (access, elevation, range), evaluated at 1 Hz
        self.stations = []
        for st in self.ground["stations"]:
            gl = groundLocation.GroundLocation()
            gl.ModelTag = st["name"]
            gl.planetRadius = R_EARTH
            # WGS84 geodetic -> Earth-fixed position (Basilisk's specifyLocation assumes a sphere)
            gl.specifyLocationPCPF(wgs84_ecef(st["lat_deg"], st["lon_deg"], st["alt_m"]).reshape(3, 1).tolist())
            gl.minimumElevation = math.radians(st["mask_deg"])
            gl.planetInMsg.subscribeTo(self.earth_msg)
            gl.addSpacecraftToModel(sc.scStateOutMsg)
            self._add("env1hz", gl)
            self.stations.append(gl)

    def _initial_rate(self) -> np.ndarray:
        ini = self.sc.initial
        if ini.random_rate_deg_s:
            rng = self.seeds.rng("initial_tumble")
            u = rng.normal(size=3)
            return np.radians(ini.random_rate_deg_s) * u / np.linalg.norm(u)
        return np.radians(np.array(ini.rate_deg_s, float))

    # ---------------------------------------------------------------- run
    def init(self):
        self.sim.InitializeSimulation()
        self.t_ns = 0

    def step_to(self, t_ns: int):
        self.sim.ConfigureStopTime(int(t_ns))
        self.sim.ExecuteSimulation()
        self.t_ns = int(t_ns)
        self._cache = {}

    def _cached(self, key, fn):
        c = getattr(self, "_cache", None)
        if c is None:
            c = self._cache = {}
        if key not in c:
            c[key] = fn()
        return c[key]

    # ---------------------------------------------------------------- truth accessors
    def state(self):
        def rd():
            s = self.scObject.scStateOutMsg.read()
            return np.array(s.r_BN_N), np.array(s.v_BN_N), np.array(s.sigma_BN), np.array(s.omega_BN_B)
        return self._cached("state", rd)

    def dcm_BN(self):
        return self._cached("dcm", lambda: np.array(rbk.MRP2C(self.state()[2])))

    def sun_pos_N(self):
        return np.array(self.sun_msg.read().PositionVector)

    def moon_pos_N(self):
        return np.array(self.moon_msg.read().PositionVector)

    def shadow_factor(self) -> float:
        return float(self.eclipse.eclipseOutMsgs[0].read().shadowFactor)

    def b_field_N(self):
        return self._cached("b", lambda: np.array(self.magfield.envOutMsgs[0].read().magField_N))

    def density(self) -> float:
        return float(self.atmo.envOutMsgs[0].read().neutralDensity)

    def wheel_speeds(self):
        return np.array(self.rws.rwSpeedOutMsg.read().wheelSpeeds[: len(self.rw_axes)])

    def access(self):
        return [gl.accessOutMsgs[0].read() for gl in self.stations]

    # ---------------------------------------------------------------- actuator inputs (from device layer)
    def set_rw_torque(self, tau):
        p = messaging.ArrayMotorTorqueMsgPayload()
        p.motorTorque = list(map(float, tau)) + [0.0] * (36 - len(tau))
        self.rw_cmd_msg.write(p, self.t_ns)

    def set_mtb_dipole(self, m):
        p = messaging.MTBCmdMsgPayload()
        p.mtbDipoleCmds = list(map(float, m)) + [0.0] * (36 - len(m))
        self.mtb_cmd_msg.write(p, self.t_ns)

    def set_residual_dipole_torque(self, m_res_B, extra_B=None):
        """Residual-dipole torque m x B, plus an optional constant body-fixed disturbance (test knob)."""
        b_B = self.dcm_BN() @ self.b_field_N()
        tq = np.cross(m_res_B, b_B)
        if extra_B is not None:
            tq = tq + extra_B
        p = messaging.CmdTorqueBodyMsgPayload()
        p.torqueRequestBody = tq.tolist()
        self.ext_torque_msg.write(p, self.t_ns)
