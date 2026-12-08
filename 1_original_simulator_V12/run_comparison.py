"""Reproducible paired comparison, 1 Hz official CSV interpolated at dt=0.1 s."""
import argparse
from pathlib import Path
import numpy as np
import pandas as pd
from config import HESSConfig
from cycles import load_cycle_csv
import simulate
from controllers_m6 import Controller as M6Controller

parser=argparse.ArgumentParser()
parser.add_argument('--seconds',type=float,default=120)
parser.add_argument('--out',default='results')
parser.add_argument('--voltage',type=float,default=None)
a=parser.parse_args(); out=Path(a.out);out.mkdir(exist_ok=True,parents=True)
rows=[]
for cyc in ['WLTP','UDDS']:
    cycle=load_cycle_csv(Path(__file__).with_name(cyc+'.csv'),dt=.1)
    cycle=cycle[cycle.time_s<=a.seconds].copy()
    for v0 in ([a.voltage] if a.voltage is not None else [350.,267.]):
        cfg=HESSConfig(sc_v0=v0)
        for method in ['M5','M6']:
            simulate.Controller=M6Controller if method=='M6' else __import__('controllers').Controller
            df=simulate.run_simulation(cycle,'M5_AdaptiveFuzzyMPC',cfg)
            df.to_csv(out/f'{cyc}_{int(v0)}_{method}.csv',index=False)
            rows.append(dict(cycle=cyc,seconds=a.seconds,sc_v0=v0,method=method,
               rms_bat_a=np.sqrt(np.mean(df.I_bat_A**2)),vdc_rmse_v=np.sqrt(np.mean((df.Vdc_V-cfg.vdc_ref)**2)),
               operating_sc_violation_steps=int((df.SOC_sc<cfg.sc_soc_min-1e-6).sum()),
               physical_constraint_flag_steps=int(df.constraint_flag.sum()),
               sc_delta_wh=float(.5*cfg.sc_cap_f*(df.V_sc_V.iloc[-1]**2-v0*v0)/3600),
               solve_p99_ms=float(df.solve_time_ms.quantile(.99))))
    print('Finished',cyc,flush=True)
pd.DataFrame(rows).to_csv(out/'summary.csv',index=False)
print(pd.DataFrame(rows).to_string(index=False))
