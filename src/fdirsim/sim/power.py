"""Electrical power system truth model (custom): solar arrays, Li-ion pack, loads.

Battery: 1-RC equivalent-circuit model per cell, scaled to the pack
(series s, parallel p). Terminal voltage V = OCV(SOC, T) + I*R0(T) + V_rc
(I > 0 = charging). Resistances follow an Arrhenius law in temperature,
which is what makes cold batteries hit the low-voltage cutoff early.

Energy bookkeeping (gate b):
  chemical energy  E_chem(Q) = s*p * integral_0^Q OCV_25(q) dq   (state function)
  every joule that enters the battery terminals is split into
    dE_chem + R0 loss + R1 loss + dE_C1 + coulombic loss + entropic term
  so that  E_in_solar - shunt - mppt loss - loads - dcdc loss - batt losses = dE_chem + dE_C1
  holds to discretisation error; gate b measures that residual.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

T25 = 298.15


@dataclass
class EnergyLedger:
    solar_available: float = 0.0   # J at array output (before MPPT)
    shunted: float = 0.0           # J not taken because battery full / current limited
    mppt_loss: float = 0.0
    loads: float = 0.0             # J consumed by loads (load side of DC-DC)
    dcdc_loss: float = 0.0
    r0_loss: float = 0.0
    r1_loss: float = 0.0
    coulombic_loss: float = 0.0
    entropic: float = 0.0          # reversible heat from OCV temperature dependence
    unserved: float = 0.0          # load energy not delivered (UVLO)
    fade_adjust: float = 0.0       # change of E_chem(Q) caused by capacity fade at constant charge

    def as_dict(self):
        return dict(self.__dict__)


class Battery:
    def __init__(self, cfg: dict, soc0: float, temp_c: float):
        self.s, self.p = cfg["series"], cfg["parallel"]
        self.c_cell_ah_bol = cfg["cell_capacity_ah"]
        self.r0_25, self.r1_25 = cfg["cell_r0_ohm"], cfg["cell_r1_ohm"]
        self.c1 = cfg["cell_c1_f"]
        self.eta_c = cfg["coulombic_efficiency"]
        self.soc_tab = np.array(cfg["ocv_soc"])
        self.ocv_tab = np.array(cfg["ocv_v"])
        self.k_ocv_t = cfg["ocv_temp_coeff_v_per_c"]
        self.ea_r = cfg["r_arrhenius_k"]
        self.fade_cal = cfg["fade_calendar_per_sqrt_day"]
        self.fade_cyc = cfg["fade_per_equiv_cycle"]
        self.v_min, self.v_max = cfg["v_cell_min"], cfg["v_cell_max"]
        self.i_chg_max = cfg["charge_current_limit_a"]
        # cumulative-integral table of OCV_25 for the chemical-energy state function
        x = np.linspace(0, 1, 2001)
        ocv = np.interp(x, self.soc_tab, self.ocv_tab)
        self._x = x
        self._eint = np.concatenate([[0], np.cumsum(0.5 * (ocv[1:] + ocv[:-1]) * np.diff(x))])  # V * (fraction)
        self.temp_c = temp_c
        self.days = 0.0
        self.ah_throughput = 0.0
        self.capacity_scale = 1.0     # fault injection: cell loss / capacity loss multiplies this
        self.cells_failed = 0         # number of failed parallel strings
        self.q_ah = soc0 * self.capacity_ah()   # pack charge
        self.v_rc = 0.0               # pack RC voltage
        self.i = 0.0
        self.v_term = self.ocv_pack()

    # ---------------------------------------------------------------- properties
    def faded_cell_ah(self):
        fade = self.fade_cal * np.sqrt(max(self.days, 0.0)) + self.fade_cyc * self.ah_throughput / (2 * self.c_cell_ah_bol * self.p)
        return self.c_cell_ah_bol * max(0.0, 1.0 - fade)

    def capacity_ah(self):
        key = (self.days, self.ah_throughput, self.cells_failed, self.capacity_scale)
        if getattr(self, "_cap_key", None) != key:
            self._cap_key = key
            self._cap = self.faded_cell_ah() * (self.p - self.cells_failed) * self.capacity_scale
        return self._cap

    @property
    def soc(self):
        c = self.capacity_ah()
        return min(max(self.q_ah / c, 0.0), 1.0) if c > 0 else 0.0

    def ocv_cell(self, soc=None, temp_c=None):
        soc = self.soc if soc is None else soc
        temp_c = self.temp_c if temp_c is None else temp_c
        return float(np.interp(soc, self.soc_tab, self.ocv_tab)) + self.k_ocv_t * (temp_c - 25.0)

    def ocv_pack(self):
        return self.s * self.ocv_cell()

    def _arr(self):
        return np.exp(self.ea_r * (1.0 / (self.temp_c + 273.15) - 1.0 / T25))

    def r0_pack(self):
        p_eff = max(self.p - self.cells_failed, 1)
        return self.s * self.r0_25 * self._arr() / p_eff

    def r1_pack(self):
        p_eff = max(self.p - self.cells_failed, 1)
        return self.s * self.r1_25 * self._arr() / p_eff

    def c1_pack(self):
        p_eff = max(self.p - self.cells_failed, 1)
        return self.c1 * p_eff / self.s

    def e_chem(self, q_ah=None, c_ah=None):
        """Chemical energy (J) as state function of charge at the 25 C OCV curve."""
        c = self.capacity_ah() if c_ah is None else c_ah
        q = self.q_ah if q_ah is None else q_ah
        if c <= 0:
            return 0.0
        frac = min(max(q / c, 0.0), 1.0)
        return float(self.s * np.interp(frac, self._x, self._eint) * c * 3600.0)

    def e_c1(self):
        return 0.5 * self.c1_pack() * self.v_rc**2

    # ---------------------------------------------------------------- dynamics
    def current_for_power(self, p_w):
        """Terminal current giving terminal power p_w (charge positive)."""
        e = self.ocv_pack() + self.v_rc
        r0 = self.r0_pack()
        disc = e * e + 4 * r0 * p_w
        if disc < 0:   # demand exceeds what the pack can deliver at any current
            return -e / (2 * r0), False
        return (-e + np.sqrt(disc)) / (2 * r0), True

    def step(self, i_a, dt, ledger: EnergyLedger):
        """Apply terminal current i_a (A, + charge) for dt seconds."""
        c = self.capacity_ah()
        ocv25 = self.s * float(np.interp(self.soc, self.soc_tab, self.ocv_tab))
        e_before = self.e_chem()
        r0, r1, c1 = self.r0_pack(), self.r1_pack(), self.c1_pack()
        # exact solution of the RC branch over dt with constant current
        tau = r1 * c1
        a = np.exp(-dt / tau)
        v_rc0 = self.v_rc
        v_rc1 = i_a * r1 + (v_rc0 - i_a * r1) * a
        # energy dissipated in R1 = integral of (V_rc^2 / R1) for the exponential trajectory
        d0 = v_rc0 - i_a * r1
        r1_loss = (i_a * r1) ** 2 / r1 * dt + 2 * i_a * d0 * tau * (1 - a) + d0 * d0 / r1 * tau / 2 * (1 - a * a)
        self.v_term = self.ocv_pack() + i_a * r0 + 0.5 * (v_rc0 + v_rc1)
        dq = (self.eta_c * i_a if i_a > 0 else i_a) * dt / 3600.0
        self.q_ah = min(max(self.q_ah + dq, 0.0), c)
        self.v_rc = v_rc1
        self.ah_throughput += abs(i_a) * dt / 3600.0
        self.days += dt / 86400.0
        self.i = i_a
        e_after = self.e_chem()
        ledger.fade_adjust += e_after - self.e_chem(c_ah=c)
        ledger.r0_loss += i_a * i_a * r0 * dt
        ledger.r1_loss += r1_loss
        if i_a > 0:
            ledger.coulombic_loss += (1 - self.eta_c) * i_a * ocv25 * dt
        # entropic/reversible: the part of terminal energy explained by OCV(T) != OCV25
        ledger.entropic += (self.ocv_pack() - ocv25) * i_a * dt
        return e_after - e_before

    def heat_w(self, dt_hint=1.0):
        return self.i * self.i * self.r0_pack() + self.v_rc**2 / self.r1_pack()


@dataclass
class PowerOut:
    p_solar_avail: float
    p_solar_used: float
    p_loads: float
    p_batt: float
    i_batt: float
    v_batt: float
    soc: float
    uvlo: bool
    panel_i: list = field(default_factory=list)
    load_heat: dict = field(default_factory=dict)


class PowerSystem:
    """Solar + battery + loads. Loads are set per step by the caller (switch states, RW, MTQ)."""

    def __init__(self, craft: dict, soc0: float, temp_c: float):
        self.cfg = craft
        self.sol = craft["solar"]
        self.loads_cfg = craft["loads_w"]
        self.batt = Battery(craft["battery"], soc0, temp_c)
        facets = {f["name"]: f for f in craft["structure"]["facets"]}
        self.panels = []
        for pnl in self.sol["panels"]:
            f = facets[pnl["facet"]]
            self.panels.append({"name": pnl["name"], "normal": np.array(f["normal"], float),
                                "area": f["area"] * self.sol["packing_factor"],
                                "node": pnl["thermal_node"], "degradation": 1.0, "deployed": True})
        self.ledger = EnergyLedger()
        self.uvlo = False
        self.eps = craft["eps"]
        self.solar_constant = craft["thermal"]["solar_constant_w_m2"]

    def panel_power(self, sun_b_hat, shadow, temps_c, sun_dist_au=1.0):
        out = []
        for pnl in self.panels:
            if not pnl["deployed"] and pnl["name"] != "body_py":
                # stowed wing: cells face the body; no illumination
                out.append(0.0)
                continue
            cos = max(0.0, float(pnl["normal"] @ sun_b_hat))
            t = temps_c.get(pnl["node"], self.sol["ref_temp_c"])
            eta = self.sol["cell_efficiency_bol"] * (1 + self.sol["temp_coeff_per_c"] * (t - self.sol["ref_temp_c"]))
            out.append(self.solar_constant / sun_dist_au**2 * pnl["area"] * eta * cos * shadow * pnl["degradation"])
        return out

    def load_power(self, switches: dict, rw_mech_w: float, rw_torque_abs: float, mtq_dipole_am2):
        """Return (total load power W, dict of per-component power for heat mapping)."""
        L = self.loads_cfg
        on = {k: L[k] for k in ("obc", "eps", "adcs_electronics", "gyro", "magnetometer", "css", "rx")}
        if switches.get("star_tracker", True):
            on["star_tracker"] = L["star_tracker"]
        if switches.get("tx", False):
            on["tx"] = L["tx"]
        if switches.get("payload", False):
            on["payload"] = L["payload"]
        if switches.get("heater_battery", False):
            on["heater_battery"] = L["heater_battery"]
        on["rw"] = 4 * L["rw_idle"] + abs(rw_mech_w) / L["rw_motor_eff"] + L["rw_torque_coeff_w_per_nm"] * rw_torque_abs
        on["mtq"] = L["mtq_w_per_am2_sq"] * float(np.sum(np.square(mtq_dipole_am2)))
        return sum(on.values()), on

    def step(self, dt, sun_b_hat, shadow, temps_c, switches, rw_mech_w=0.0, rw_torque_abs=0.0,
             mtq_dipole=(0, 0, 0)) -> PowerOut:
        b = self.batt
        b.temp_c = temps_c.get("battery", b.temp_c)
        L = self.ledger
        panel_p = self.panel_power(sun_b_hat, shadow, temps_c)
        p_avail = float(sum(panel_p))
        eta_m, eta_d = self.sol["mppt_efficiency"], self.loads_cfg["dcdc_efficiency"]
        p_load, per = self.load_power(switches, rw_mech_w, rw_torque_abs, mtq_dipole)

        # EPS hardware UVLO with hysteresis: cuts every load (including the OBC)
        v_cell = b.v_term / b.s
        if not self.uvlo and v_cell < self.eps["uvlo_cell_v"]:
            self.uvlo = True
        elif self.uvlo and b.ocv_pack() / b.s > self.eps["uvlo_recover_cell_v"]:
            self.uvlo = False
        if self.uvlo:
            L.unserved += p_load * dt
            p_load, per = 0.0, {}

        p_draw = p_load / eta_d          # battery-bus side of the DC-DC
        p_net = p_avail * eta_m - p_draw  # terminal power if all solar is taken
        i, ok = b.current_for_power(p_net)
        p_used = p_avail
        # charge limits: current limit and top-of-charge voltage clamp -> MPPT backs off
        v_lim = b.v_max * b.s
        if i > 0:
            i_max = b.i_chg_max
            # current at which terminal voltage hits the limit (with present V_rc)
            i_v = (v_lim - b.ocv_pack() - b.v_rc) / b.r0_pack()
            i_cap = max(0.0, min(i_max, i_v))
            if b.soc >= 0.999:
                i_cap = 0.0
            if i > i_cap:
                i = i_cap
                v = b.ocv_pack() + i * b.r0_pack() + b.v_rc
                p_used = (v * i + p_draw) / eta_m
        if not ok:
            # the pack cannot supply the demand: voltage collapses -> UVLO next step
            self.uvlo = True
        L.solar_available += p_avail * dt
        L.shunted += (p_avail - p_used) * dt
        L.mppt_loss += p_used * (1 - eta_m) * dt
        L.loads += p_load * dt
        L.dcdc_loss += (p_draw - p_load) * dt
        b.step(i, dt, L)
        heat = dict(per)
        heat["dcdc_loss"] = p_draw - p_load
        heat["battery_joule"] = b.heat_w()
        return PowerOut(p_avail, p_used, p_load, b.v_term * i, i, b.v_term, b.soc, self.uvlo,
                        panel_i=[pp / max(b.v_term, 1e-3) for pp in panel_p], load_heat=heat)

    def closure(self, e_chem0, e_c10):
        """Energy residual (J): what came in minus everything accounted, minus storage change."""
        L, b = self.ledger, self.batt
        stored = (b.e_chem() - e_chem0) + (b.e_c1() - e_c10) - L.fade_adjust
        accounted = (L.solar_available - L.shunted - L.mppt_loss - L.loads - L.dcdc_loss
                     - L.r0_loss - L.r1_loss - L.coulombic_loss - L.entropic)
        return accounted - stored, stored
