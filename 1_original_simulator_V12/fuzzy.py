import numpy as np
from config import HESSConfig

def _c01(x):
    return float(np.clip(x, 0.0, 1.0))

def adaptive_fuzzy_scheduler(p, dp, soc_b, soc_sc, vdc, c:HESSConfig):
    """V9 micro-retuning of the unchanged V7/V8 simplified supervisor.

    Fuzzy logic no longer creates a battery-power target. It only schedules MPC
    weights in a narrow, bounded interval and applies a small SC reserve correction.
    This preserves the optimizer's authority while adapting priorities online.
    """
    traction = _c01(max(p, 0.0) / max(0.75*c.motor_power_max_kw, 1e-9))
    brake = _c01(max(-p, 0.0) / max(0.85*c.regen_power_max_kw, 1e-9))
    transient = _c01(abs(dp) / 70.0)
    v_err = _c01(abs(vdc-c.vdc_ref) / 12.0)
    bat_low = _c01((0.48-soc_b) / 0.23)
    sc_dev = (soc_sc-c.sc_soc0)

    stress = _c01(0.32*traction + 0.50*transient + 0.10*bat_low + 0.08*v_err)

    # V9 micro-retuning: architecture unchanged; only four scalar coefficients differ from V8.
    # Stronger battery-current emphasis is used to clear the >=2% RMS-current gate on WLTP-like operation.
    fi = np.clip(1.00 + 4.50*stress + 0.70*transient, 0.80, 5.00)
    fdi = np.clip(1.00 + 1.10*stress + 0.38*transient, 0.80, 2.80)
    fv = np.clip(1.00 + 0.82*v_err + 0.28*transient + 0.08*brake, 0.98, 2.10)
    # Relax SC running tracking under stress so the SC can absorb transients, then
    # tighten tracking as stored-energy drift approaches the fairness band.
    drift = _c01(abs(sc_dev)/0.030)
    fsc = np.clip(1.00 - 1.00*stress + 0.15*drift, 0.25, 1.15)

    # V8 keeps the same mild-reserve architecture but limits its excursion to +/-1.2%.
    reserve = 0.007*traction + 0.004*transient - 0.010*brake
    if dp < -20.0:
        reserve -= 0.003*_c01((-dp-20.0)/60.0)
    sc_ref = float(np.clip(c.sc_soc0 + reserve, c.sc_soc0-0.012, c.sc_soc0+0.012))

    b_lim = c.battery_power_discharge_max_kw*np.clip((soc_b-c.battery_soc_min)/0.30, 0.55, 1.0)
    s_lim = c.sc_power_discharge_max_kw*np.clip((soc_sc-c.sc_soc_min)/0.20, 0.40, 1.0)

    return {
        "w_i": float(c.w_i*fi),
        "w_di": float(c.w_di*fdi),
        "w_vdc": float(c.w_vdc*fv),
        "w_sc": float(c.w_sc*fsc),
        "soc_sc_ref": sc_ref,
        "soc_sc_terminal_ref": float(c.sc_soc0),
        "bat_discharge_limit_kw": float(b_lim),
        "sc_discharge_limit_kw": float(s_lim),
        "sc_charge_limit_kw": float(c.sc_power_charge_max_kw),
        "w_track_scale": 0.0,
    }
