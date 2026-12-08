import time, json, pandas as pd
from config import HESSConfig
from cycles import load_cycle_csv
from revision_sim import simulate, summarize
ref=pd.read_csv('results_verified/summary.csv'); ref2=pd.read_csv('results_full/summary.csv')
out=[]
for cyc,m,v0 in [('UDDS','M3',350.),('UDDS','M5',350.),('UDDS','M5',267.),('UDDS','M6',267.)]:
    cfg=HESSConfig(sc_v0=v0); cy=load_cycle_csv(f'{cyc}.csv',dt=.1)
    t=time.time(); s=summarize(simulate(cy,m,cfg),cfg,v0); el=time.time()-t
    if v0==350:
        r=ref[(ref.cycle==cyc)&(ref.scenario=='nominal')&(ref.method.str.startswith(m))].iloc[0]; rr=r.rms_ibat_a; rv=r.vdc_rmse_v
    else:
        r=ref2[(ref2.cycle==cyc)&(ref2.method==m)].iloc[0]; rr=r.rms_bat_a; rv=r.vdc_rmse_v
    print(cyc,m,v0,'new',s['rms_ibat_a'],s['vdc_rmse_v'],'frozen',rr,rv,'sec',round(el,1),flush=True)
