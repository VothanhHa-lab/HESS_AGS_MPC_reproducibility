import numpy as np
from config import HESSConfig


def _evaluate_candidates(cand, p_dem, dp, state, prev_pb, weights, c:HESSConfig,
                         pb_target=None, target_scale=None):
    """Evaluate battery-power candidates with energy-neutral SC prediction."""
    cand = np.asarray(cand, dtype=float)
    n = cand.size
    N = c.horizon
    dt = c.dt
    k = np.arange(1, N + 1, dtype=float)
    pd = np.clip(p_dem + dp * dt * k, -c.regen_power_max_kw, c.motor_power_max_kw)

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
        ptotal = pd[j] + c.kvdc_kw_per_v * (c.vdc_ref - vdc)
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
        infeasible |= (socsc < c.sc_soc_min + 0.002) | (socsc > c.sc_soc_max - 0.002)

        mismatch = pb_act + psc_act - pd[j]
        vdc += mismatch * 1000 * dt / np.maximum(c.cdc_f * np.maximum(vdc, 300.0), 1.0)

        cost += weights["w_i"] * (ib / c.battery_current_max_a) ** 2
        cost += weights["w_di"] * (di / c.battery_current_max_a) ** 2
        cost += weights["w_sc"] * (socsc - weights["soc_sc_ref"]) ** 2
        cost += weights["w_vdc"] * ((vdc - c.vdc_ref) / 25.0) ** 2
        # V8: targeted retuning retains the V7 soft running energy-neutral deadband. The SC may buffer transients
        # freely inside the band, while larger drift is penalized.
        running_err = np.maximum(np.abs(socsc-c.sc_soc0)-c.sc_running_tolerance, 0.0)
        cost += c.w_energy_neutral * running_err ** 2

        viol += np.maximum(0, c.battery_soc_min - socb) ** 2 + np.maximum(0, socb - c.battery_soc_max) ** 2
        viol += np.maximum(0, c.sc_soc_min - socsc) ** 2 + np.maximum(0, socsc - c.sc_soc_max) ** 2
        viol += (np.maximum(0, np.abs(ib) - c.battery_current_max_a) / c.battery_current_max_a) ** 2

    cost /= N
    terminal_ref = weights.get("soc_sc_terminal_ref", c.sc_soc0)
    terminal_socsc = (esc - c.sc_energy_min_j) / esc_span
    # V8 terminal fairness uses a slightly tighter internal deadband while still avoiding exact
    # equality at every receding horizon.
    terminal_err = np.maximum(np.abs(terminal_socsc-terminal_ref)-c.sc_terminal_tolerance, 0.0)
    cost += c.w_terminal_sc * terminal_err**2
    cost += c.terminal_penalty_scale*c.penalty*terminal_err**2

    cost += (1.35 * c.w_du) * ((cand - prev_pb) / max(c.battery_power_discharge_max_kw, 1)) ** 2
    if pb_target is not None:
        scale = weights.get("w_track_scale", 1.0) if target_scale is None else target_scale
        cost += (c.w_track * scale) * ((cand - pb_target) / max(c.battery_power_discharge_max_kw, 1)) ** 2
    cost += c.penalty * viol
    return cost, infeasible


def predictive_mpc(p_dem, dp, state, prev_pb, weights, c:HESSConfig,
                   pb_target=None, target_scale=None):
    """Two-stage coarse-to-fine dependency-free MPC."""
    lo = -c.battery_power_charge_max_kw
    hi = min(c.battery_power_discharge_max_kw,
             weights.get("bat_discharge_limit_kw", c.battery_power_discharge_max_kw))
    if hi <= lo + 1e-12:
        return float(lo), 0.0

    ncoarse = max(5, int(c.n_candidates))
    coarse = np.linspace(lo, hi, ncoarse)
    ccost, bad_coarse = _evaluate_candidates(coarse, p_dem, dp, state, prev_pb, weights, c,
                                 pb_target=pb_target, target_scale=target_scale)
    ic = int(np.argmin(np.where(bad_coarse, np.inf, ccost))) if (~bad_coarse).any() else int(np.argmin(ccost)); pb0 = float(coarse[ic])
    coarse_step = (hi - lo) / max(ncoarse - 1, 1)
    span = max(float(c.mpc_fine_span_coarse_steps) * coarse_step, 0.25)
    flo = max(lo, pb0 - span); fhi = min(hi, pb0 + span)
    nfine = max(7, int(c.mpc_fine_candidates))
    if fhi <= flo + 1e-12:
        return pb0, float(ccost[ic])
    fine = np.linspace(flo, fhi, nfine)
    fcost, bad_fine = _evaluate_candidates(fine, p_dem, dp, state, prev_pb, weights, c,
                                 pb_target=pb_target, target_scale=target_scale)
    jf = int(np.argmin(np.where(bad_fine, np.inf, fcost))) if (~bad_fine).any() else int(np.argmin(fcost))
    return float(fine[jf]), float(fcost[jf])
