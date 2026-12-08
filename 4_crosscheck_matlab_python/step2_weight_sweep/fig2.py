import pandas as pd, json, glob, numpy as np, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams.update({'font.size':9,'pdf.fonttype':42,'font.family':'DejaVu Sans'})
d=pd.read_csv('summary_E1.csv')
rows=[json.load(open(f)) for f in glob.glob('runs/E2_*seed*.json')]
n=pd.DataFrame(rows)
fig,ax=plt.subplots(2,3,figsize=(7.16,4.9))
sty={'M3':dict(marker='o',color='#1f5fa8',ls='-'),'M5':dict(marker='s',color='#c0392b',ls='--')}
panels=[('UDDS','nom'),('WLTP','nom'),('HWFET','nom'),('US06','nom'),('UDDS','noise'),('WLTP','noise')]
for a,(c,mode) in zip(ax.flat,panels):
    for m in ['M3','M5']:
        if mode=='nom':
            g=d[(d.cycle==c)&(d.method==m)&(d.k.isin([1,2,3]))].sort_values('k'); x,y=g.Vdc_rmse.values,g.Ib_rms.values; ks=g.k.values; xe=ye=None
        else:
            g=n[(n.cycle==c)&(n.method==m)].groupby('k'); s=g[['Vdc_rmse','Ib_rms']].agg(['mean','std']).sort_index()
            x,y=s[('Vdc_rmse','mean')].values,s[('Ib_rms','mean')].values; xe,ye=s[('Vdc_rmse','std')].values,s[('Ib_rms','std')].values; ks=s.index.values
        a.errorbar(x,y,xerr=xe,yerr=ye,label=m+'(k)',ms=4.5,lw=1.2,capsize=2,**sty[m])
        for xi,yi,k in zip(x,y,ks):
            a.annotate(f"{k:g}",(xi,yi),textcoords='offset points',xytext=(4,2) if m=='M3' else (-9,-10),fontsize=7.5,color=sty[m]['color'])
    a.set_title(f"{c}, {'noise-free' if mode=='nom' else '20 noise seeds'}",fontsize=9)
    a.grid(alpha=.3); a.margins(x=0.2,y=0.15)
    a.set_xlabel('DC-link RMSE (V)',fontsize=8.5); a.set_ylabel('Battery-current RMS (A)',fontsize=8.5)
h,l=ax[0,0].get_legend_handles_labels(); fig.legend(h,['M3(k): fixed weights, base current weights x k','M5(k): scheduled weights, base current weights x k'],loc='upper center',ncol=2,fontsize=8,frameon=False)
fig.tight_layout(rect=(0,0,1,0.95)); fig.savefig('FigR3_Pareto.pdf'); fig.savefig('FigR3_Pareto.png',dpi=300)
# tables
def f(v,p): return f"{v:.{p}f}"
L=[]
for c in ['WLTP','UDDS','HWFET','US06']:
  for m in ['M3','M5']:
    for k in [1,2,3]:
      r=d[(d.cycle==c)&(d.method==m)&(d.k==k)].iloc[0]
      L.append(f"{c} & {m} & {k} & {f(r.Ib_rms,2)} & {f(r.Ib_peak,1)} & {f(r.Vdc_rmse,3)} & {f(r.loss_tot_Wh,1)} & {f(r.thr_sc_Wh,0)} & {int(r.N_puns_1kW)} \\\\")
  L.append("\\midrule")
open('tab_sweep.tex','w').write("\n".join(L[:-1]))
N=[]
for c in ['WLTP','UDDS']:
  for m in ['M3','M5']:
    for k in [1,2,3]:
      g=n[(n.cycle==c)&(n.method==m)&(n.k==k)]; assert len(g)==20
      N.append(f"{c} & {m} & {k} & {g.Ib_rms.mean():.2f} $\\pm$ {g.Ib_rms.std():.2f} & {g.Ib_peak.mean():.1f} & {g.Vdc_rmse.mean():.3f} & {g.loss_tot_Wh.mean():.1f} \\\\")
  N.append("\\midrule")
open('tab_noise_sweep.tex','w').write("\n".join(N[:-1]))
print(open('tab_sweep.tex').read()); print(open('tab_noise_sweep.tex').read())
