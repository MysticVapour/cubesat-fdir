"""Lumped-node thermal truth model (custom, deliberately coarse).

C_i dT_i/dt = Q_solar + Q_albedo + Q_earthIR - Q_radiated + sum_j G_ij (T_j - T_i) + Q_internal

External fluxes use flat-plate view factors with the crude approximations
listed in the fidelity ledger (uniform albedo, (R/r)^2 Earth view factor,
cosine of solar zenith at the sub-satellite point for albedo). It predicts
orbital temperature *trends* and heater duty cycles, not absolute
temperatures to a few degC.
"""
from __future__ import annotations

import numpy as np

SIGMA = 5.670374419e-8


class ThermalNetwork:
    def __init__(self, craft: dict, t0_c: float):
        th = craft["thermal"]
        self.nodes = list(th["nodes"].keys())
        self.idx = {n: i for i, n in enumerate(self.nodes)}
        self.C = np.array([th["nodes"][n]["mass"] * th["nodes"][n]["cp"] for n in self.nodes])
        self.T = np.full(len(self.nodes), t0_c + 273.15)
        self.G = np.zeros((len(self.nodes),) * 2)
        for k, g in th["conductance_w_per_k"].items():
            a, b = k.split("-")
            self.G[self.idx[a], self.idx[b]] = self.G[self.idx[b], self.idx[a]] = g
        facets = {f["name"]: f for f in craft["structure"]["facets"]}
        cell_facets = {p["facet"] for p in craft["solar"]["panels"]}
        surf = th["surface"]
        self.ext = []   # (node index, area, normal, alpha, eps, is_cell)
        for n in self.nodes:
            for fn in th["nodes"][n].get("facets", []):
                f = facets[fn]
                if fn in cell_facets:
                    s = surf["cells"]
                elif fn.endswith("_back"):
                    s = surf["wing_back"]
                else:
                    s = surf["body"]
                self.ext.append((self.idx[n], f["area"], np.array(f["normal"], float), s["alpha"], s["eps"],
                                 fn in cell_facets))
        self.diss = th["dissipation_node"]
        self.albedo = th["albedo"]
        self.q_ir = th["earth_ir_w_m2"]
        self.S = th["solar_constant_w_m2"]
        self.heater_override = None   # fault injection: None / True (stuck on) / False (stuck off)

    def temps_c(self):
        return {n: float(self.T[i] - 273.15) for n, i in self.idx.items()}

    def step(self, dt, sun_b, shadow, nadir_b, r_over_R, sun_zenith_cos, electrical_out_w, load_heat_w):
        """sun_b: unit Sun vector (body), nadir_b: unit nadir (body), electrical_out_w: {node: W} removed
        from absorbed sunlight by the solar cells, load_heat_w: {load: W} dissipated internally."""
        Q = np.zeros(len(self.nodes))
        vf = 1.0 / max(r_over_R, 1.0) ** 2      # flat-plate view factor to Earth, facing nadir
        for i, area, n, a, e, _ in self.ext:
            cs = max(0.0, float(n @ sun_b))
            cn = max(0.0, float(n @ nadir_b))
            Q[i] += a * self.S * area * cs * shadow
            Q[i] += a * self.S * self.albedo * area * cn * vf * max(0.0, sun_zenith_cos)
            Q[i] += e * self.q_ir * area * cn * vf
            Q[i] -= e * SIGMA * area * self.T[i] ** 4
        for node, w in electrical_out_w.items():
            Q[self.idx[node]] -= w
        for load, w in load_heat_w.items():
            node = self.diss.get(load, "structure")
            Q[self.idx[node]] += w
        Q += self.G @ self.T - self.G.sum(axis=1) * self.T
        self.T = self.T + dt * Q / self.C
        return self.temps_c()
