import pandas as pd, numpy as np, json
R='results_revision/'
T1=pd.read_csv(R+'T1_nominal_4cycles.csv'); T3=pd.read_csv(R+'T3_noise_seeds.csv')
S=pd.read_csv(R+'summary_revision.csv'); X=pd.read_csv(R+'summary_extra.csv')
L=pd.read_csv(R+'lipschitz_samples.csv'); FS=pd.read_csv(R+'T6_frequency_split.csv')
o={}
# Table: four-cycle nominal + interventions
rows=[]
for cy in ['WLTP','UDDS','HWFET','US06']:
    for m in ['M3','M5']:
        r=T1[(T1.cycle==cy)&(T1.method==m)].iloc[0]
        clips=int(r.ib_clip+r.socb_clip+r.esc_clip+r.vdc_clip+r.curtail+r.plantclip)
        rows.append(f"{cy} & {m} & {r.rms:.3f} & {r.peak:.3f} & {r.Js:.4f} & {r.rmse:.3f} & {r.pre:.2f} & {r.unserved:.3f} & {r.umax:.2f} & {int(r.u1)} & {clips} \\\\")
    rows.append("\\midrule")
o['tab_four']="\n".join(rows[:-1])
# noise table
rows=[]
for cy in ['WLTP','UDDS','HWFET','US06']:
    a=T3[(T3.cycle==cy)&(T3.metric=='rms_ibat_a')].iloc[0]; b=T3[(T3.cycle==cy)&(T3.metric=='vdc_rmse_v')].iloc[0]
    rows.append(f"{cy} & {a.M3_mean:.3f} $\\pm$ {a.M3_sd:.3f} & {a.M5_mean:.3f} $\\pm$ {a.M5_sd:.3f} & {a.diff_mean:.3f} [{a.ci_lo:.3f}, {a.ci_hi:.3f}] & {int(a.n_M5_better)}/20 & {b.diff_mean:.4f} [{b.ci_lo:.4f}, {b.ci_hi:.4f}] & {int(b.n_M5_better)}/20 \\\\")
o['tab_noise']="\n".join(rows)
# mismatch on held-out
rows=[]
for cy in ['HWFET','US06']:
    for g,lab in [('rb+20','$R_b+20\\%$'),('csc-20','$C_{sc}-20\\%$')]:
        for m in ['M3','M5']:
            r=S[(S.group==g)&(S.cycle==cy)&(S.method==m)].iloc[0]
            rows.append(f"{cy} & {lab} & {m} & {r.rms_ibat_a:.3f} & {r.peak_abs_ibat_a:.3f} & {r.vdc_rmse_v:.3f} & {r.unserved_abs_kwh:.3f} \\\\")
o['tab_mismatch_heldout']="\n".join(rows)
# ablation
rows=[]
for cy in ['WLTP','UDDS']:
    def g(sel): return sel.iloc[0]
    m3=T1[(T1.cycle==cy)&(T1.method=='M3')].iloc[0]
    rows.append(f"{cy} & M3 (fixed weights) & {m3.rms:.3f} & {m3.peak:.3f} & {m3.rmse:.3f} & {T1[(T1.cycle==cy)&(T1.method=='M3')].iloc[0].dE:+.3f} \\\\")
    for sc in [0.0,0.5]:
        r=S[(S.group=='sched_scale')&(S.cycle==cy)&(S.sched==sc)].iloc[0]
        rows.append(f"{cy} & M5, multipliers $\\times{sc:g}$ & {r.rms_ibat_a:.3f} & {r.peak_abs_ibat_a:.3f} & {r.vdc_rmse_v:.3f} & {r.terminal_sc_wh:+.3f} \\\\")
    m5=T1[(T1.cycle==cy)&(T1.method=='M5')].iloc[0]
    rows.append(f"{cy} & M5 (nominal, $\\times1$) & {m5.rms:.3f} & {m5.peak:.3f} & {m5.rmse:.3f} & {m5.dE:+.3f} \\\\")
    r=S[(S.group=='sched_scale')&(S.cycle==cy)&(S.sched==1.5)].iloc[0]
    rows.append(f"{cy} & M5, multipliers $\\times1.5$ & {r.rms_ibat_a:.3f} & {r.peak_abs_ibat_a:.3f} & {r.vdc_rmse_v:.3f} & {r.terminal_sc_wh:+.3f} \\\\")
    r=X[X.cycle==cy].iloc[0]
    rows.append(f"{cy} & M5 without reserve term & {r.rms_ibat_a:.3f} & {r.peak_abs_ibat_a:.3f} & {r.vdc_rmse_v:.3f} & {r.terminal_sc_wh:+.3f} \\\\")
    r=S[(S.group=='retain_coarse')&(S.cycle==cy)].iloc[0]
    rows.append(f"{cy} & M5, best coarse retained & {r.rms_ibat_a:.3f} & {r.peak_abs_ibat_a:.3f} & {r.vdc_rmse_v:.3f} & {r.terminal_sc_wh:+.3f} \\\\")
    rows.append("\\midrule")
o['tab_ablation']="\n".join(rows[:-1])
# frequency
rows=[]
for cy in ['WLTP','UDDS','HWFET','US06']:
    vals=[]
    for m in ['M3','M5']:
        b=FS[(FS.cycle==cy)&(FS.method==m)&(FS.fc_hz==0.05)].iloc[0].bat_share
        b2=FS[(FS.cycle==cy)&(FS.method==m)&(FS.fc_hz==0.1)].iloc[0].bat_share
        rg=FS[(FS.cycle==cy)&(FS.method==m)&(FS.fc_hz.isna())].iloc[0].regen_bat_frac
        vals.append((b,b2,rg))
    rows.append(f"{cy} & {100*vals[0][0]:.1f} & {100*vals[1][0]:.1f} & {100*vals[0][1]:.1f} & {100*vals[1][1]:.1f} & {100*vals[0][2]:.1f} & {100*vals[1][2]:.1f} \\\\")
o['tab_freq']="\n".join(rows)
# near-boundary extended
rows=[]
def nb(g,cy,m):
    return S[(S.group==g)&(S.cycle==cy)&(S.method==m)].iloc[0]
for g,lab,cys in [('near267','Nominal',['WLTP','UDDS','HWFET','US06']),('near267_csc-20','$C_{sc}-20\\%$',['WLTP','UDDS']),('hill267','10\\% grade',['WLTP','US06'])]:
    for cy in cys:
        for m in ['M5','M6']:
            r=nb(g,cy,m)
            rows.append(f"{lab} & {cy} & {m} & {int(r.sc_below_008)} & {r.min_soc_sc:.5f} & {int(r.fallback_any)} & {r.rms_ibat_a:.3f} & {r.peak_abs_ibat_a:.1f} & {r.vdc_rmse_v:.3f} & {r.vdc_max_abs_v:.2f} \\\\")
    rows.append("\\midrule")
o['tab_m6ext']="\n".join(rows[:-1])
nn=S[S.group=='near267_noise']
rows=[]
for cy in ['WLTP','UDDS']:
    for m in ['M5','M6']:
        g=nn[(nn.cycle==cy)&(nn.method==m)]
        rows.append(f"10 noise seeds & {cy} & {m} & {int(g.sc_below_008.max())} & {g.min_soc_sc.min():.5f} & {g.fallback_any.mean():.1f} & {g.rms_ibat_a.mean():.3f} & {g.peak_abs_ibat_a.mean():.1f} & {g.vdc_rmse_v.mean():.3f} & {g.vdc_max_abs_v.mean():.2f} \\\\")
o['tab_m6noise']="\n".join(rows)
# margin
rows=[]
for cy in ['WLTP','UDDS']:
    for mg in [0.0,0.001,0.002,0.005,0.010]:
        r=nb('near267',cy,'M6') if mg==0.002 else S[(S.group=='margin')&(S.cycle==cy)&(np.isclose(S.margin,mg))].iloc[0]
        rows.append(f"{cy} & {mg:.3f} & {int(r.sc_below_008)} & {r.min_soc_sc:.5f} & {r.rms_ibat_a:.3f} & {r.vdc_rmse_v:.3f} & {r.terminal_sc_wh:+.2f} \\\\")
    rows.append("\\midrule")
o['tab_margin']="\n".join(rows[:-1])
# timing
rows=[]
for cy in ['WLTP','UDDS','HWFET','US06']:
    for m in ['M3','M5']:
        r=T1[(T1.cycle==cy)&(T1.method==m)].iloc[0]
        rows.append(f"{cy} & {m} & {r.tmean:.2f} & {r.t99:.2f} & {r.tmax:.2f} & {int(r.n20)} \\\\")
o['tab_timing']="\n".join(rows)
json.dump(o,open(R+'tex_tables.json','w'),indent=1)
# lipschitz summary
for cy,g in L.groupby('cycle'):
    print(cy,len(g),g.L_emp.median(),g.L_emp.max(),g.bound.median(),g.bound.max(),g.gap.median(),g.gap.max(),g.J_f.median())
print(S.solve_mean_ms.min(),S.solve_mean_ms.max(),S.solve_p99_ms.max(),S.solve_max_ms.max(),S.solve_over_20ms.sum(),S.steps.sum(),(S.solve_max_ms>100).sum(),len(S))
