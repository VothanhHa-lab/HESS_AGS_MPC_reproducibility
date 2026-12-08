"""Regenerate Table 17 of the revised manuscript (ten noisy seeds 2026-2035 at Vsc(0)=267 V,
WLTP and UDDS, M5 and M6, without / with the scalar Kalman filter on the SC energy).
Usage: python run_kf_table.py   (about 40 min on 2 cores; seeds from numpy default_rng(seed))"""
import os, sys, json, numpy as np
from concurrent.futures import ProcessPoolExecutor
here = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, here)
import hess_ref as h
CYC = os.path.join(here, '..', 'cycles')

def run(a):
    c, m, s, kf = a
    k, _ = h.simulate(os.path.join(CYC, c + '.csv'), m, Vsc0=267, noise_seed=s, kf=kf)
    return (c, m, kf, s, float(k['Ib_rms']), float(k['Ib_peak']), float(k['Vdc_rmse']), float(k['dV_pre']),
            int(k['N_fallback']), int(k['N_sc_lt_008']), float(k['min_SOCsc']))

if __name__ == '__main__':
    jobs = [(c, m, s, kf) for c in ["WLTP", "UDDS"] for m in ["M5", "M6"] for kf in [False, True] for s in range(2026, 2036)]
    with ProcessPoolExecutor() as ex:
        R = list(ex.map(run, jobs))
    print('Cycle Method Filter  Ib_RMS  max|Ib|  RMSE_Vdc  dVmax  N_fb  N<0.08(max)  minSOCsc(min)')
    for c in ['WLTP', 'UDDS']:
        for m in ['M5', 'M6']:
            for kf in [False, True]:
                X = [r for r in R if r[0] == c and r[1] == m and r[2] == kf]
                mean = lambda i: np.mean([x[i] for x in X])
                print(f"{c:5s} {m:3s} {'Kalman' if kf else 'none':6s} {mean(4):7.2f} {mean(5):8.1f} {mean(6):8.2f} {mean(7):6.1f} "
                      f"{mean(8):6.1f} {max(x[9] for x in X):6d} {min(x[10] for x in X):10.4f}")
