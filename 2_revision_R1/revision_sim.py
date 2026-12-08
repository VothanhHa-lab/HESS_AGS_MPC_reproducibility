"""Instrumented simulation used for the reviewer-requested revision experiments.

The controller/predictor/plant equations are those of the frozen V12 package
(mpc.py, mpc_m6.py, fuzzy.py, controllers.py, plant.py).  This module only
(i) generalises the M6 screening margin, (ii) optionally retains the best coarse
candidate in the fine grid, and (iii) logs plant interventions, command
saturation, unserved power, pre-clipping DC-link voltage and M6 fallbacks.
Reproduction of the frozen results is checked in check_reproduction.py.
"""
import time
import numpy as np
import pandas as pd
from config import HESSConfig
from vehicle import vehicle_demand
from fuzzy import adaptive_fuzzy_scheduler


# ---------------------------------------------------------------------------
# Predictor / cost (verbatim copy of mpc_m6._evaluate_candidates, margin made a
# parameter; margin=None reproduces mpc._evaluate_candidates exactly).
# ---------------------------------------------------------------------------
def evaluate_candidates(cand, p_dem, dp, state, prev_pb, weights, c, margin=None):
    cand = np.asarray(cand, dtype=float)
    n = cand.size
    N = c.horizon
    dt = c.dt
    k = np.arange(1, N + 1, dtype=float)
    pd_ = np.clip(p_dem + dp * dt * k, -c.regen_power_max_kw, c.motor_power_max_kw)
    pb_act = np.full(n, state["pb_act"], float)
    psc_act = np.full(n, state["psc_act"], float)
    vdc = np.full(n, state["vdc"], float)
    esc = np.full(n, state["esc_j"], float)
    socb = np.full(n, state["soc_b"], float)
    prev_i = np.full(n, state["ibat"], float)
    ab = 1 - np.exp(-dt / max(c.tau_bat_s, 1e-6))
    asc = 1 - np.exp(-dt / max(c.tau_sc_s, 1e-6))
    cost = np.zeros(n)
    viol = np.zeros(n)
    infeasible = np.zeros(n, dtype=bool)
    battE = c.battery_energy_kwh * 3.6e6
    esc_span = max(c.sc_energy_max_j - c.sc_energy_min_j, 1e-9)
    lo = -c.battery_power_charge_max_kw
    hi = min(c.battery_power_discharge_max_kw,
             weights.get("bat_discharge_limit_kw", c.battery_power_discharge_max_kw))
    psc_dis_lim = min(c.sc_power_discharge_max_kw,
                      weights.get("sc_discharge_limit_kw", c.sc_power_discharge_max_kw))
    psc_ch_lim = min(c.sc_power_charge_max_kw,
                     weights.get("sc_charge_limit_kw", c.sc_power_charge_max_kw))
    for j in range(N):
        ptotal = pd_[j] + c.kvdc_kw_per_v * (c.vdc_ref - vdc)
        psc_cmd = np.clip(ptotal - cand, -psc_ch_lim, psc_dis_lim)
        pb_cmd = np.clip(ptotal - psc_cmd, lo, hi)
        pb_act += ab * (pb_cmd - pb_act)
        psc_act += asc * (psc_cmd - psc_act)
        p_cell = np.where(pb_act >= 0, pb_act / c.eta_dc_bat, pb_act * c.eta_dc_bat)
        ib = p_cell * 1000.0 / max(state["vbat"], 1.0)
        di = ib - prev_i
        prev_i = ib
        socb -= p_cell * 1000 * dt / battE
        psc_cell = np.where(psc_act >= 0, psc_act / c.eta_dc_sc, psc_act * c.eta_dc_sc)
        esc -= psc_cell * 1000 * dt
        socsc = (esc - c.sc_energy_min_j) / esc_span
        if margin is not None:
            infeasible |= (socsc < c.sc_soc_min + margin) | (socsc > c.sc_soc_max - margin)
        mismatch = pb_act + psc_act - pd_[j]
        vdc += mismatch * 1000 * dt / np.maximum(c.cdc_f * np.maximum(vdc, 300.0), 1.0)
        cost += weights["w_i"] * (ib / c.battery_current_max_a) ** 2
        cost += weights["w_di"] * (di / c.battery_current_max_a) ** 2
        cost += weights["w_sc"] * (socsc - weights["soc_sc_ref"]) ** 2
        cost += weights["w_vdc"] * ((vdc - c.vdc_ref) / 25.0) ** 2
        running_err = np.maximum(np.abs(socsc - c.sc_soc0) - c.sc_running_tolerance, 0.0)
        cost += c.w_energy_neutral * running_err ** 2
        viol += np.maximum(0, c.battery_soc_min - socb) ** 2 + np.maximum(0, socb - c.battery_soc_max) ** 2
        viol += np.maximum(0, c.sc_soc_min - socsc) ** 2 + np.maximum(0, socsc - c.sc_soc_max) ** 2
        viol += (np.maximum(0, np.abs(ib) - c.battery_current_max_a) / c.battery_current_max_a) ** 2
    cost /= N
    terminal_ref = weights.get("soc_sc_terminal_ref", c.sc_soc0)
    terminal_socsc = (esc - c.sc_energy_min_j) / esc_span
    terminal_err = np.maximum(np.abs(terminal_socsc - terminal_ref) - c.sc_terminal_tolerance, 0.0)
    cost += c.w_terminal_sc * terminal_err ** 2
    cost += c.terminal_penalty_scale * c.penalty * terminal_err ** 2
    cost += (1.35 * c.w_du) * ((cand - prev_pb) / max(c.battery_power_discharge_max_kw, 1)) ** 2
    cost += c.penalty * viol
    return cost, infeasible


def command_interval(weights, c):
    lo = -c.battery_power_charge_max_kw
    hi = min(c.battery_power_discharge_max_kw,
             weights.get("bat_discharge_limit_kw", c.battery_power_discharge_max_kw))
    return lo, hi


def search(p_dem, dp, state, prev_pb, weights, c, margin=None, retain_coarse=False, info=None):
    """Coarse-to-fine search. info (dict) receives fallback flags."""
    lo, hi = command_interval(weights, c)
    if hi <= lo + 1e-12:
        return float(lo), 0.0
    ncoarse = max(5, int(c.n_candidates))
    coarse = np.linspace(lo, hi, ncoarse)
    ccost, bad_c = evaluate_candidates(coarse, p_dem, dp, state, prev_pb, weights, c, margin)
    if margin is not None and (~bad_c).any():
        ic = int(np.argmin(np.where(bad_c, np.inf, ccost)))
    else:
        ic = int(np.argmin(ccost))
    fb_c = margin is not None and not (~bad_c).any()
    pb0 = float(coarse[ic])
    coarse_step = (hi - lo) / max(ncoarse - 1, 1)
    span = max(float(c.mpc_fine_span_coarse_steps) * coarse_step, 0.25)
    flo = max(lo, pb0 - span); fhi = min(hi, pb0 + span)
    nfine = max(7, int(c.mpc_fine_candidates))
    if fhi <= flo + 1e-12:
        if info is not None:
            info.update(fb_coarse=fb_c, fb_fine=False, n_admissible_c=int((~bad_c).sum()))
        return pb0, float(ccost[ic])
    fine = np.linspace(flo, fhi, nfine)
    if retain_coarse:
        fine = np.append(fine, pb0)
    fcost, bad_f = evaluate_candidates(fine, p_dem, dp, state, prev_pb, weights, c, margin)
    if margin is not None and (~bad_f).any():
        jf = int(np.argmin(np.where(bad_f, np.inf, fcost)))
    else:
        jf = int(np.argmin(fcost))
    fb_f = margin is not None and not (~bad_f).any()
    if info is not None:
        info.update(fb_coarse=fb_c, fb_fine=fb_f, n_admissible_c=int((~bad_c).sum()),
                    coarse_best_cost=float(ccost[ic]), fine_best_cost=float(fcost[jf]))
    return float(fine[jf]), float(fcost[jf])


# ---------------------------------------------------------------------------
# Controller (logic of controllers.Controller for M3 / M5 / M6)
# ---------------------------------------------------------------------------
class RevController:
    def __init__(self, method, c, margin=None, retain_coarse=False, sched_scale=None, no_reserve=False):
        assert method in ("M3", "M5", "M6")
        self.method = method; self.c = c
        self.margin = margin if method == "M6" else None
        if method == "M6" and margin is None:
            self.margin = 0.002
        self.retain = retain_coarse; self.prev_pb = 0.0
        self.sched_scale = sched_scale
        self.no_reserve = no_reserve

    def fixed(self):
        c = self.c
        return {"w_i": c.w_i, "w_di": c.w_di, "w_vdc": c.w_vdc, "w_sc": c.w_sc,
                "soc_sc_ref": float(c.sc_soc0), "soc_sc_terminal_ref": float(c.sc_soc0),
                "bat_discharge_limit_kw": c.battery_power_discharge_max_kw,
                "sc_discharge_limit_kw": c.sc_power_discharge_max_kw,
                "sc_charge_limit_kw": c.sc_power_charge_max_kw, "w_track_scale": 0.0}

    def weights(self, p, dp, s):
        c = self.c
        if self.method == "M3":
            return self.fixed()
        w = adaptive_fuzzy_scheduler(p, dp, s["soc_b"], s["soc_sc"], s["vdc"], c)
        if self.no_reserve:
            w["soc_sc_ref"] = float(c.sc_soc0)
        if self.sched_scale is not None:
            # Sensitivity: scale the deviation of each multiplier from its nominal 1.
            for key, base in (("w_i", c.w_i), ("w_di", c.w_di), ("w_vdc", c.w_vdc), ("w_sc", c.w_sc)):
                f = w[key] / base
                w[key] = base * (1.0 + self.sched_scale * (f - 1.0))
        return w

    def step(self, p, dp, s, info):
        t0 = time.perf_counter(); c = self.c
        w = self.weights(p, dp, s)
        pb, cost = search(p, dp, s, self.prev_pb, w, c, self.margin, self.retain, info)
        ptotal = p + c.kvdc_kw_per_v * (c.vdc_ref - s["vdc"])
        psc_dis = min(c.sc_power_discharge_max_kw, w.get("sc_discharge_limit_kw", c.sc_power_discharge_max_kw))
        psc_ch = min(c.sc_power_charge_max_kw, w.get("sc_charge_limit_kw", c.sc_power_charge_max_kw))
        psc_raw = ptotal - pb
        psc = float(np.clip(psc_raw, -psc_ch, psc_dis))
        info["sc_cmd_sat"] = bool(abs(psc - psc_raw) > 1e-9)
        pb_raw = ptotal - psc
        pb = float(np.clip(pb_raw, -c.battery_power_charge_max_kw, c.battery_power_discharge_max_kw))
        info["bat_cmd_sat"] = bool(abs(pb - pb_raw) > 1e-9)
        self.prev_pb = pb
        return pb, psc, (time.perf_counter() - t0) * 1000.0, cost, w


# ---------------------------------------------------------------------------
# Instrumented plant (equations identical to plant.HESSPlant.step)
# ---------------------------------------------------------------------------
class InstrumentedPlant:
    def __init__(self, cfg):
        self.cfg = cfg; self.soc_b = cfg.battery_soc0; self.esc_j = cfg.sc_energy0_j
        self.vdc = cfg.vdc_ref; self.pb_act = 0.0; self.psc_act = 0.0; self.ibat = 0.0
        self.vbat = cfg.battery_v_nom

    def _ocv(self):
        return self.cfg.battery_v_nom * (0.91 + 0.1125 * self.soc_b)

    def _battery_current(self, p_dc_kw, ev):
        c = self.cfg; p_cell_kw = p_dc_kw / c.eta_dc_bat if p_dc_kw >= 0 else p_dc_kw * c.eta_dc_bat
        voc = max(self._ocv(), 1.0); r = max(c.battery_r0_ohm, 1e-6); p = p_cell_kw * 1000.0
        disc = voc * voc - 4 * r * p
        if disc >= 0:
            i = (voc - np.sqrt(disc)) / (2 * r)
        else:
            i = np.sign(p) * c.battery_current_max_a; ev["ib_clip"] += 1
        if abs(i) > c.battery_current_max_a:
            ev["ib_clip"] += 1
        i = float(np.clip(i, -c.battery_current_max_a, c.battery_current_max_a)); return i, voc - r * i

    def state(self):
        c = self.cfg; soc_sc = (self.esc_j - c.sc_energy_min_j) / max(c.sc_energy_max_j - c.sc_energy_min_j, 1e-9)
        return {"soc_b": float(self.soc_b), "soc_sc": float(soc_sc), "vdc": float(self.vdc), "vbat": float(self.vbat),
                "vsc": float(np.sqrt(max(2 * self.esc_j / c.sc_cap_f, 0))), "esc_j": float(self.esc_j),
                "ibat": float(self.ibat), "pb_act": float(self.pb_act), "psc_act": float(self.psc_act)}

    def step(self, pb_cmd_kw, psc_cmd_kw, p_dem_kw):
        c = self.cfg
        ev = dict(pb_cmd_clip=0, psc_cmd_clip=0, ib_clip=0, socb_clip=0, sc_energy_curtail=0,
                  sc_curtail_kwh=0.0, esc_clip=0, vdc_clip=0, vdc_preclip_dev=0.0)
        pb_c = float(np.clip(pb_cmd_kw, -c.battery_power_charge_max_kw, c.battery_power_discharge_max_kw))
        psc_c = float(np.clip(psc_cmd_kw, -c.sc_power_charge_max_kw, c.sc_power_discharge_max_kw))
        ev["pb_cmd_clip"] = int(abs(pb_c - pb_cmd_kw) > 1e-9); ev["psc_cmd_clip"] = int(abs(psc_c - psc_cmd_kw) > 1e-9)
        pb_cmd_kw, psc_cmd_kw = pb_c, psc_c
        nsub = max(1, int(np.ceil(c.dt / 0.05))); dt = c.dt / nsub
        for _ in range(nsub):
            ab = 1 - np.exp(-dt / max(c.tau_bat_s, 1e-6)); asc = 1 - np.exp(-dt / max(c.tau_sc_s, 1e-6))
            self.pb_act += ab * (pb_cmd_kw - self.pb_act); self.psc_act += asc * (psc_cmd_kw - self.psc_act)
            ib, vb = self._battery_current(self.pb_act, ev); self.ibat, self.vbat = ib, vb
            sb = self.soc_b - ib * dt / (c.battery_capacity_ah * 3600)
            if sb < c.battery_soc_min or sb > c.battery_soc_max:
                ev["socb_clip"] += 1
            self.soc_b = float(np.clip(sb, c.battery_soc_min, c.battery_soc_max))
            p_cell_kw = self.psc_act / c.eta_dc_sc if self.psc_act >= 0 else self.psc_act * c.eta_dc_sc
            p0 = p_cell_kw
            if p_cell_kw > 0:
                mx = max((self.esc_j - c.sc_energy_min_j) / (1000 * dt), 0.0); p_cell_kw = min(p_cell_kw, mx); self.psc_act = p_cell_kw * c.eta_dc_sc
            elif p_cell_kw < 0:
                mx = max((c.sc_energy_max_j - self.esc_j) / (1000 * dt), 0.0); p_cell_kw = max(p_cell_kw, -mx); self.psc_act = p_cell_kw / c.eta_dc_sc
            if abs(p0 - p_cell_kw) > 1e-9:
                ev["sc_energy_curtail"] += 1; ev["sc_curtail_kwh"] += abs(p0 - p_cell_kw) * dt / 3600
            e_raw = self.esc_j - p_cell_kw * 1000 * dt
            if e_raw < c.sc_energy_min_j - 1e-6 or e_raw > c.sc_energy_max_j + 1e-6:
                ev["esc_clip"] += 1
            self.esc_j = float(np.clip(e_raw, c.sc_energy_min_j, c.sc_energy_max_j))
            mismatch_kw = self.pb_act + self.psc_act - p_dem_kw
            e_dc_raw = 0.5 * c.cdc_f * self.vdc * self.vdc + mismatch_kw * 1000 * dt
            v_raw = np.sqrt(max(2 * e_dc_raw / c.cdc_f, 0.0))
            ev["vdc_preclip_dev"] = max(ev["vdc_preclip_dev"], abs(v_raw - c.vdc_ref))
            e_dc = max(e_dc_raw, 0.5 * c.cdc_f * (0.8 * c.vdc_ref) ** 2)
            v_new = float(np.clip(np.sqrt(2 * e_dc / c.cdc_f), 0.80 * c.vdc_ref, 1.20 * c.vdc_ref))
            if abs(v_new - v_raw) > 1e-9:
                ev["vdc_clip"] += 1
            self.vdc = v_new
        return self.state(), ev


# ---------------------------------------------------------------------------
def simulate(cycle, method, ctrl_cfg=None, plant_cfg=None, noise_seed=None,
             margin=None, retain_coarse=False, grade_scenario="nominal",
             sched_scale=None, record=True, no_reserve=False):
    """Paired-campaign simulator (measured-channel convention of run_verified_campaign)."""
    nominal = ctrl_cfg or HESSConfig()
    plant_cfg = plant_cfg or nominal
    demand = vehicle_demand(cycle, plant_cfg, grade_scenario)
    # demand saturation by the traction/regen limits (unmet wheel demand)
    plant = InstrumentedPlant(plant_cfg)
    ctrl = RevController(method, nominal, margin, retain_coarse, sched_scale, no_reserve)
    rng = np.random.default_rng(noise_seed) if noise_seed is not None else None
    rows = []
    previous = float(demand.P_dem_kW.iloc[0])
    P = demand.P_dem_kW.to_numpy(); T = demand.time_s.to_numpy()
    for i in range(len(P)):
        power = float(P[i]); measured_power = power
        state = plant.state()
        vsc_meas, soc_b_meas, vdc_meas = state["vsc"], state["soc_b"], state["vdc"]
        if rng is not None:
            soc_b_meas = float(np.clip(soc_b_meas + rng.normal(0, .002), 0, 1))
            vsc_meas = float(max(0, vsc_meas + rng.normal(0, 1.0)))
            vdc_meas = float(vdc_meas + rng.normal(0, .7))
            measured_power = float(power + rng.normal(0, 1.0))
        est = dict(state)
        est["soc_b"] = soc_b_meas; est["vsc"] = vsc_meas; est["vdc"] = vdc_meas
        est["esc_j"] = .5 * nominal.sc_cap_f * vsc_meas ** 2
        est["soc_sc"] = (est["esc_j"] - nominal.sc_energy_min_j) / (nominal.sc_energy_max_j - nominal.sc_energy_min_j)
        dp = (measured_power - previous) / nominal.dt if i else 0.0
        info = {}
        pb, ps, ms, cost, w = ctrl.step(measured_power, dp, est, info)
        after, ev = plant.step(pb, ps, power)
        rows.append((T[i], power, pb, ps, after["pb_act"], after["psc_act"], after["ibat"], after["vdc"],
                     after["soc_sc"], after["vsc"], after["soc_b"], ms,
                     power - after["pb_act"] - after["psc_act"],
                     int(info.get("fb_coarse", False)), int(info.get("fb_fine", False)),
                     int(info.get("sc_cmd_sat", False)), int(info.get("bat_cmd_sat", False)),
                     ev["pb_cmd_clip"], ev["psc_cmd_clip"], ev["ib_clip"], ev["socb_clip"],
                     ev["sc_energy_curtail"], ev["sc_curtail_kwh"], ev["esc_clip"], ev["vdc_clip"],
                     ev["vdc_preclip_dev"], w["w_i"], w["w_di"], w["w_vdc"], w["w_sc"]))
        previous = measured_power
    cols = ("time_s", "p_dem_kw", "pb_cmd_kw", "psc_cmd_kw", "pb_kw", "psc_kw", "ibat_a", "vdc_v", "soc_sc",
            "vsc_v", "soc_b", "solve_ms", "unserved_kw", "fb_coarse", "fb_fine", "sc_cmd_sat", "bat_cmd_sat",
            "plant_pb_cmd_clip", "plant_psc_cmd_clip", "ib_clip", "socb_clip", "sc_energy_curtail",
            "sc_curtail_kwh", "esc_clip", "vdc_clip", "vdc_preclip_dev", "w_i", "w_di", "w_vdc", "w_sc")
    return pd.DataFrame(rows, columns=cols)


def summarize(df, c=None, v0=None):
    c = c or HESSConfig(); v0 = c.sc_v0 if v0 is None else v0
    i = df.ibat_a.to_numpy()
    di = np.diff(i, prepend=i[0]) / c.dt
    u = df.unserved_kw.to_numpy()
    return dict(
        steps=len(df), rms_ibat_a=float(np.sqrt(np.mean(i ** 2))), peak_abs_ibat_a=float(np.max(np.abs(i))),
        di_rms_aps=float(np.sqrt(np.mean(di ** 2))),
        vdc_rmse_v=float(np.sqrt(np.mean((df.vdc_v - c.vdc_ref) ** 2))),
        vdc_max_abs_v=float(np.max(np.abs(df.vdc_v - c.vdc_ref))),
        vdc_preclip_max_v=float(df.vdc_preclip_dev.max()),
        terminal_sc_wh=float(.5 * c.sc_cap_f * (df.vsc_v.iloc[-1] ** 2 - v0 ** 2) / 3600),
        sc_below_008=int((df.soc_sc < c.sc_soc_min - 1e-6).sum()), min_soc_sc=float(df.soc_sc.min()),
        unserved_abs_kwh=float(np.sum(np.abs(u)) * c.dt / 3600), unserved_max_kw=float(np.max(np.abs(u))),
        unserved_gt1kw_steps=int((np.abs(u) > 1.0).sum()),
        fallback_coarse=int(df.fb_coarse.sum()), fallback_fine=int(df.fb_fine.sum()),
        fallback_any=int(((df.fb_coarse + df.fb_fine) > 0).sum()),
        sc_cmd_sat=int(df.sc_cmd_sat.sum()), bat_cmd_sat=int(df.bat_cmd_sat.sum()),
        plant_cmd_clip=int((df.plant_pb_cmd_clip + df.plant_psc_cmd_clip).sum()),
        ib_clip=int(df.ib_clip.sum()), socb_clip=int(df.socb_clip.sum()),
        sc_energy_curtail=int(df.sc_energy_curtail.sum()), sc_curtail_wh=float(df.sc_curtail_kwh.sum() * 1000),
        esc_clip=int(df.esc_clip.sum()), vdc_clip=int(df.vdc_clip.sum()),
        solve_mean_ms=float(df.solve_ms.mean()), solve_p99_ms=float(df.solve_ms.quantile(.99)),
        solve_max_ms=float(df.solve_ms.max()), solve_over_20ms=int((df.solve_ms > 20).sum()))
