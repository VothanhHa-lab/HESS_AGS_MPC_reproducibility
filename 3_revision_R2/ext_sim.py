"""Second-round (R2) extensions run on the ORIGINAL simulator (V12 equations, R1 revision_sim).

Adds to revision_sim.simulate, without touching the controller, predictor or plant:
  * kf=True   : scalar Kalman filter on the controller-side SC energy (Table 19);
  * cfg / plant_cfg with scaled base weights w_i, w_di (weight-scale sweep, Section 5.10),
                or modified C_dc / C_sc (sizing sensitivity, Section 5.10);
  * loss and throughput metrics computed from the logged per-step trajectories.
Noise convention, seeds and logging are those of revision_sim.simulate (R1).
"""
import numpy as np
import pandas as pd
from config import HESSConfig
from vehicle import vehicle_demand
from revision_sim import RevController, InstrumentedPlant, summarize


def simulate_ext(cycle, method, ctrl_cfg=None, plant_cfg=None, noise_seed=None, margin=None,
                 kf=False, kf_sigP=2.0, kf_sigV=1.0):
    nominal = ctrl_cfg or HESSConfig()
    plant_cfg = plant_cfg or nominal
    demand = vehicle_demand(cycle, plant_cfg, "nominal")
    plant = InstrumentedPlant(plant_cfg)
    ctrl = RevController(method, nominal, margin, False, None, False)
    rng = np.random.default_rng(noise_seed) if noise_seed is not None else None
    rows = []
    previous = float(demand.P_dem_kW.iloc[0])
    P = demand.P_dem_kW.to_numpy(); T = demand.time_s.to_numpy()
    kx = kP = None
    for i in range(len(P)):
        power = float(P[i]); measured_power = power
        state = plant.state()
        vsc_meas, soc_b_meas, vdc_meas = state["vsc"], state["soc_b"], state["vdc"]
        if rng is not None:  # identical draw order to revision_sim.simulate
            soc_b_meas = float(np.clip(soc_b_meas + rng.normal(0, .002), 0, 1))
            vsc_meas = float(max(0, vsc_meas + rng.normal(0, 1.0)))
            vdc_meas = float(vdc_meas + rng.normal(0, .7))
            measured_power = float(power + rng.normal(0, 1.0))
        if kf:
            # predict with the SC branch power of the last step (nominal efficiency), update with the
            # energy computed from the measured voltage; R linearised around the measurement.
            y = .5 * nominal.sc_cap_f * vsc_meas ** 2
            R = (nominal.sc_cap_f * max(vsc_meas, 1.0) * kf_sigV) ** 2
            Q = (1000.0 * kf_sigP * nominal.dt) ** 2
            if kx is None:
                kx, kP = y, R
            else:
                pa = state["psc_act"]
                pc = pa / nominal.eta_dc_sc if pa >= 0 else pa * nominal.eta_dc_sc
                kx -= 1000.0 * pc * nominal.dt; kP += Q
                g = kP / (kP + R); kx += g * (y - kx); kP *= (1 - g)
            vsc_meas = float(np.sqrt(2 * max(kx, 1.0) / nominal.sc_cap_f))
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


def losses(df, c):
    """Battery ohmic loss R_b I_b^2 and converter losses from the per-step logs (Wh), SC throughput (Wh)."""
    dt = c.dt
    ohm = float(np.sum(c.battery_r0_ohm * df.ibat_a.to_numpy() ** 2) * dt / 3600)

    def conv(p, eta):
        p = np.asarray(p)
        return float(np.sum(np.where(p >= 0, p * (1 / eta - 1), -p * (1 - eta))) * 1000 * dt / 3600)
    cb = conv(df.pb_kw, c.eta_dc_bat); cs = conv(df.psc_kw, c.eta_dc_sc)
    thr = float(np.sum(np.abs(df.psc_kw.to_numpy())) * 1000 * dt / 3600)
    return dict(loss_ohm_wh=ohm, loss_conv_b_wh=cb, loss_conv_sc_wh=cs, loss_tot_wh=ohm + cb + cs,
                thr_sc_wh=thr)
