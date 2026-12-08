"""Regenerate paired baselines and plant-only uncertainty experiments.

The controller always holds the nominal HESSConfig.  Supercapacitor voltage is
the measured physical quantity; its energy estimate uses nominal capacitance.
"""
from pathlib import Path
import hashlib
import numpy as np
import pandas as pd
from config import HESSConfig
from cycles import load_cycle_csv
from vehicle import vehicle_demand
from plant import HESSPlant
from controllers import Controller

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'results_verified'
OUT.mkdir(exist_ok=True)
METHODS = ('M1_RuleBased', 'M2_Fuzzy', 'M3_MPC', 'M5_AdaptiveFuzzyMPC')
SCENARIOS = ('nominal', 'rbat_plus20_plant_only', 'csc_minus20_plant_only', 'sensor_noise_measured')


def simulate(cycle, method, scenario, nominal):
    plant_cfg = nominal
    if scenario == 'rbat_plus20_plant_only':
        plant_cfg = nominal.modified(battery_r0_ohm=nominal.battery_r0_ohm * 1.2)
    if scenario == 'csc_minus20_plant_only':
        plant_cfg = nominal.modified(sc_cap_f=nominal.sc_cap_f * .8)
    demand = vehicle_demand(cycle, plant_cfg, 'nominal')
    plant = HESSPlant(plant_cfg)
    controller = Controller(method, nominal)
    rng = np.random.default_rng(nominal.seed)
    records = []
    previous = float(demand.P_dem_kW.iloc[0])
    for i, row in demand.iterrows():
        power = float(row.P_dem_kW)
        measured_power = power
        state = plant.state()
        # Only physical sensor channels are supplied to the controller.
        vsc_meas = state['vsc']
        soc_b_meas = state['soc_b']
        vdc_meas = state['vdc']
        if scenario == 'sensor_noise_measured':
            soc_b_meas = float(np.clip(soc_b_meas + rng.normal(0, .002), 0, 1))
            vsc_meas = float(max(0, vsc_meas + rng.normal(0, 1.0)))
            vdc_meas = float(vdc_meas + rng.normal(0, .7))
            measured_power = float(power + rng.normal(0, 1.0))
        estimate = dict(state)
        estimate['soc_b'] = soc_b_meas
        estimate['vsc'] = vsc_meas
        estimate['vdc'] = vdc_meas
        estimate['esc_j'] = .5 * nominal.sc_cap_f * vsc_meas**2
        estimate['soc_sc'] = (estimate['esc_j'] - nominal.sc_energy_min_j) / (
            nominal.sc_energy_max_j - nominal.sc_energy_min_j)
        dp_meas = (measured_power - previous) / nominal.dt if i else 0.0
        pb, ps, solve_ms, _, _ = controller.step(measured_power, dp_meas, estimate)
        after = plant.step(pb, ps, power)
        records.append((float(row.time_s), after['ibat'], after['vdc'], after['soc_sc'],
                        after['vsc'], after['soc_b'], pb, ps, solve_ms,
                        power - after['pb_act'] - after['psc_act']))
        previous = measured_power
    return pd.DataFrame(records, columns=('time_s', 'ibat_a', 'vdc_v', 'soc_sc', 'vsc_v',
                                            'soc_b', 'pb_cmd_kw', 'psc_cmd_kw', 'solve_ms',
                                            'unserved_kw'))


def main():
    nominal = HESSConfig()
    summary = []
    hashes = {}
    for name in ('WLTP', 'UDDS'):
        path = ROOT / f'{name}.csv'
        hashes[name] = hashlib.sha256(path.read_bytes()).hexdigest()
        cycle = load_cycle_csv(path, dt=nominal.dt)
        for scenario in SCENARIOS:
            for method in (METHODS if scenario == 'nominal' else METHODS[2:]):
                frame = simulate(cycle, method, scenario, nominal)
                frame.to_csv(OUT / f'{name}_{scenario}_{method}.csv', index=False)
                current = frame.ibat_a.to_numpy()
                summary.append(dict(cycle=name, scenario=scenario, method=method,
                    steps=len(frame), rms_ibat_a=float(np.sqrt(np.mean(current**2))),
                    peak_abs_ibat_a=float(np.max(np.abs(current))),
                    vdc_rmse_v=float(np.sqrt(np.mean((frame.vdc_v - nominal.vdc_ref)**2))),
                    vdc_max_abs_v=float(np.max(np.abs(frame.vdc_v-nominal.vdc_ref))),
                    end_soc_b=float(frame.soc_b.iloc[-1]),
                    terminal_sc_wh=float(.5*nominal.sc_cap_f*(frame.vsc_v.iloc[-1]**2-nominal.sc_v0**2)/3600),
                    sc_operating_below_steps=int((frame.soc_sc < nominal.sc_soc_min-1e-6).sum()),
                    unserved_abs_kwh=float(np.sum(np.abs(frame.unserved_kw))*nominal.dt/3600),
                    solve_p99_ms=float(frame.solve_ms.quantile(.99)),
                    solve_over_20ms=int((frame.solve_ms>20).sum())))
                pd.DataFrame(summary).to_csv(OUT/'summary.csv', index=False)
                print(name, scenario, method, f"RMS={summary[-1]['rms_ibat_a']:.5f}", flush=True)
    (OUT/'MANIFEST.txt').write_text('\n'.join(f'{k}: SHA256 {v}' for k,v in hashes.items())+
        '\nController: nominal HESSConfig for all scenarios; seed 2026\n')


if __name__ == '__main__':
    main()
