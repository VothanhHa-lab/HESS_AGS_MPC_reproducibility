import pandas as pd, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
plt.rcParams.update({'font.size':9,'pdf.fonttype':42})
d=pd.read_csv('summary_E1.csv')
fig,ax=plt.subplots(2,2,figsize=(7.16,5.6))
for a,c in zip(ax.flat,['UDDS','HWFET','WLTP','US06']):
    for m,st in [('M3',dict(marker='o',color='C0',ls='-')),('M5',dict(marker='s',color='C3',ls='--'))]:
        g=d[(d.cycle==c)&(d.method==m)].sort_values('k')
        a.plot(g.Vdc_rmse,g.Ib_rms,label=f'{m}(k)',ms=5,**st)
        for _,r in g.iterrows():
            a.annotate(f"k={r.k:g}",(r.Vdc_rmse,r.Ib_rms),textcoords='offset points',xytext=(4,3 if m=='M3' else -10),fontsize=8,color=st['color'])
    a.set_title(c,fontsize=10); a.set_xlabel('DC-link RMSE (V)'); a.set_ylabel('Battery-current RMS (A)'); a.grid(alpha=.3)
    a.margins(x=0.18,y=0.12)
ax[0,0].legend(fontsize=9)
fig.tight_layout(); fig.savefig('fig_pareto.pdf'); fig.savefig('fig_pareto.png',dpi=150)
