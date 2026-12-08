import json,glob,numpy as np,pandas as pd
from scipy import stats
R=[json.load(open(f)) for f in glob.glob('runs/*.json')]
df=pd.DataFrame(R)
cols=['cycle','method','k','extra','Ib_rms','Ib_peak','Vdc_rmse','dV_pre','dEsc_Wh','Puns_int_kWh','N_puns_1kW','Nclip','N_sc_lt_008','min_SOCsc','Vdc_min','Vdc_max','loss_b_Wh','loss_cb_Wh','loss_cs_Wh','loss_tot_Wh','thr_sc_Wh','thr_b_Ah','finite']
co={'US06':0,'HWFET':1,'UDDS':2,'WLTP':3}
e1=df[df.exp=='E1'].copy(); e1['o']=e1.cycle.map(co); e1=e1.sort_values(['o','method','k'])[cols]
e1.to_csv('summary_E1.csv',index=False,float_format='%.5g')
e3=pd.concat([df[(df.exp=='E1')&(df.k==1)&df.cycle.isin(['UDDS','WLTP'])].assign(extra='Cdc0.18_base'),df[df.exp=='E3']])
e3=e3.sort_values(['cycle','method','extra'])[['cycle','method','k','extra','Cdc','Csc']+cols[4:]]
e3.to_csv('summary_E3.csv',index=False,float_format='%.5g')
e2=df[df.exp=='E2'].copy()
rows=[]
def ci(x):
    x=np.asarray(x,float); n=len(x); m=x.mean(); 
    h=stats.t.ppf(0.975,n-1)*x.std(ddof=1)/np.sqrt(n) if n>1 else np.nan
    return n,m,m-h,m+h
met=['Ib_rms','Ib_peak','Vdc_rmse','loss_tot_Wh']
for c in ['UDDS','WLTP']:
    d=e2[e2.cycle==c]
    for (m,k),g in d.groupby(['method','k']):
        for q in met:
            n,mu,lo,hi=ci(g[q]); rows.append(dict(cycle=c,config=f'{m}_k{k:g}',metric=q,n=n,mean=mu,ci_lo=lo,ci_hi=hi,n_better='',type='config'))
    piv={ (m,k):g.set_index('seed') for (m,k),g in d.groupby(['method','k'])}
    for a,b in [(('M5',1.0),('M3',2.0)),(('M5',2.0),('M3',2.0)),(('M5',1.0),('M3',1.0))]:
        if a not in piv or b not in piv: continue
        s=piv[a].index.intersection(piv[b].index)
        for q in met:
            dd=piv[a].loc[s,q]-piv[b].loc[s,q]; n,mu,lo,hi=ci(dd)
            rows.append(dict(cycle=c,config=f'{a[0]}k{a[1]:g}-{b[0]}k{b[1]:g}',metric=q,n=n,mean=mu,ci_lo=lo,ci_hi=hi,n_better=int((dd<0).sum()),type='paired_diff'))
pd.DataFrame(rows).to_csv('summary_E2.csv',index=False,float_format='%.5g')
print(e1[['cycle','method','k','Ib_rms','Ib_peak','Vdc_rmse','loss_tot_Wh','thr_sc_Wh','Nclip','N_puns_1kW']].to_string(index=False))
print(e3[['cycle','method','extra','Ib_rms','Ib_peak','Vdc_rmse','dV_pre','Nclip','N_puns_1kW','Puns_int_kWh','min_SOCsc','Vdc_min','Vdc_max','loss_tot_Wh','finite']].to_string(index=False))
print(pd.DataFrame(rows).to_string(index=False))
