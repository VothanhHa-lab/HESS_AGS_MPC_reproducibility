"""Extra ablation: M5 without the mild SC reserve (soc_sc_ref fixed at SOC_sc0)."""
from multiprocessing import Pool
import pandas as pd
from config import HESSConfig
from cycles import load_cycle_csv
from revision_sim import simulate, summarize
def run(cy):
    cfg=HESSConfig(); df=simulate(load_cycle_csv(f'{cy}.csv',dt=.1),'M5',cfg,no_reserve=True)
    s=summarize(df,cfg); s.update(group='no_reserve',cycle=cy,method='M5',v0=350.0); return s
if __name__=='__main__':
    with Pool(2) as p: r=p.map(run,['WLTP','UDDS'])
    pd.DataFrame(r).to_csv('results_revision/summary_extra.csv',index=False); print(pd.DataFrame(r)[['cycle','rms_ibat_a','vdc_rmse_v','terminal_sc_wh']])
