"""Tables, figure and key numbers for Section 5.10 and Table 19 from results_r2/all_runs.jsonl (original simulator)."""
import json, numpy as np, pandas as pd, matplotlib
from scipy import stats
matplotlib.use("Agg"); import matplotlib.pyplot as plt
r = pd.DataFrame([json.loads(l) for l in open("results_r2/all_runs.jsonl")])
K = {}
# ---------- noise-free sweep table
n = r[r.group == "sweep_nom"]
L = []
for c in ["WLTP", "UDDS", "HWFET", "US06"]:
    for m in ["M3", "M5"]:
        for k in [1.0, 2.0, 3.0]:
            x = n[(n.cycle == c) & (n.method == m) & (n.k == k)].iloc[0]
            L.append(f"{c} & {m} & {k:g} & {x.rms_ibat_a:.2f} & {x.peak_abs_ibat_a:.1f} & {x.vdc_rmse_v:.3f} & {x.loss_tot_wh:.1f} & {x.thr_sc_wh:.0f} & {int(x.unserved_gt1kw_steps)} \\\\")
    L.append("\\midrule")
open("results_r2/tab_sweep.tex", "w").write("\n".join(L[:-1]))
assert n.n_plant_events.sum() == 0, "plant events in sweep"
# ---------- noisy sweep table and paired stats
z = r[r.group == "sweep_noise"]
N = []
for c in ["WLTP", "UDDS"]:
    for m in ["M3", "M5"]:
        for k in [1.0, 2.0, 3.0]:
            g = z[(z.cycle == c) & (z.method == m) & (z.k == k)]; assert len(g) == 20
            N.append(f"{c} & {m} & {k:g} & {g.rms_ibat_a.mean():.2f} $\\pm$ {g.rms_ibat_a.std():.2f} & {g.peak_abs_ibat_a.mean():.1f} & {g.vdc_rmse_v.mean():.3f} & {g.loss_tot_wh.mean():.1f} \\\\")
    N.append("\\midrule")
open("results_r2/tab_noise_sweep.tex", "w").write("\n".join(N[:-1]))
def paired(c, a, b, met):
    A = z[(z.cycle == c) & (z.method == a[0]) & (z.k == a[1])].set_index("seed")[met]
    B = z[(z.cycle == c) & (z.method == b[0]) & (z.k == b[1])].set_index("seed")[met]
    d = (A - B).values; h = stats.t.ppf(.975, len(d) - 1) * d.std(ddof=1) / np.sqrt(len(d))
    return dict(mean=d.mean(), lo=d.mean() - h, hi=d.mean() + h, wins=int((d < 0).sum()))
P = {}
for c in ["WLTP", "UDDS"]:
    for a, b in [(("M5", 1.0), ("M3", 1.0)), (("M5", 2.0), ("M3", 2.0)), (("M5", 3.0), ("M3", 3.0)), (("M5", 1.0), ("M3", 2.0)), (("M5", 2.0), ("M3", 3.0))]:
        for met in ["rms_ibat_a", "peak_abs_ibat_a", "vdc_rmse_v", "loss_tot_wh"]:
            P[f"{c} {a[0]}k{a[1]:g}-{b[0]}k{b[1]:g} {met}"] = paired(c, a, b, met)
json.dump(P, open("results_r2/paired.json", "w"), indent=1)
for k_, v in P.items(): print(k_, {a: round(b, 3) if isinstance(b, float) else b for a, b in v.items()})
# ---------- sizing
s = r[r.group == "sizing"]
print(s[["cycle", "method", "tag", "rms_ibat_a", "peak_abs_ibat_a", "vdc_rmse_v", "loss_tot_wh", "n_plant_events", "vdc_clip", "min_soc_sc", "unserved_gt1kw_steps", "vdc_max_abs_v"]].round(3).to_string())
# ---------- KF table (Table 19)
f = r[r.group == "kf"]
T = []
for c in ["WLTP", "UDDS"]:
    for m in ["M5", "M6"]:
        for kf in [False, True]:
            g = f[(f.cycle == c) & (f.method == m) & (f.kf == kf)]; assert len(g) == 10
            T.append(dict(cycle=c, method=m, kf=kf, rms=g.rms_ibat_a.mean(), peak=g.peak_abs_ibat_a.mean(), rmse=g.vdc_rmse_v.mean(),
                          dv=g.vdc_max_abs_v.mean(), fb=g.fallback_any.mean(), nlt=int(g.sc_below_008.max()), minsoc=g.min_soc_sc.min(),
                          ev=int(g.n_plant_events.sum())))
T = pd.DataFrame(T); T.to_csv("results_r2/table19_kf.csv", index=False); print(T.round(4).to_string())
# ---------- figure
plt.rcParams.update({'font.size': 9, 'pdf.fonttype': 42, 'font.family': 'DejaVu Sans'})
fig, ax = plt.subplots(2, 3, figsize=(7.16, 4.9))
sty = {'M3': dict(marker='o', color='#1f5fa8', ls='-'), 'M5': dict(marker='s', color='#c0392b', ls='--')}
for a, (c, mode) in zip(ax.flat, [('UDDS', 'nom'), ('WLTP', 'nom'), ('HWFET', 'nom'), ('US06', 'nom'), ('UDDS', 'noise'), ('WLTP', 'noise')]):
    for m in ['M3', 'M5']:
        if mode == 'nom':
            g = n[(n.cycle == c) & (n.method == m)].sort_values('k'); x, y, ks = g.vdc_rmse_v.values, g.rms_ibat_a.values, g.k.values; xe = ye = None
        else:
            g = z[(z.cycle == c) & (z.method == m)].groupby('k')[['vdc_rmse_v', 'rms_ibat_a']].agg(['mean', 'std']).sort_index()
            x, y = g[('vdc_rmse_v', 'mean')].values, g[('rms_ibat_a', 'mean')].values
            xe, ye = g[('vdc_rmse_v', 'std')].values, g[('rms_ibat_a', 'std')].values; ks = g.index.values
        a.errorbar(x, y, xerr=xe, yerr=ye, ms=4.5, lw=1.2, capsize=2, **sty[m])
        for xi, yi, k in zip(x, y, ks):
            a.annotate(f"{k:g}", (xi, yi), textcoords='offset points', xytext=(4, 2) if m == 'M3' else (-9, -10), fontsize=7.5, color=sty[m]['color'])
    a.set_title(f"{c}, {'noise-free' if mode == 'nom' else '20 noise seeds'}", fontsize=9); a.grid(alpha=.3); a.margins(x=.2, y=.15)
    a.set_xlabel('DC-link RMSE (V)', fontsize=8.5); a.set_ylabel('Battery-current RMS (A)', fontsize=8.5)
h = [plt.Line2D([], [], **sty['M3'], ms=4.5), plt.Line2D([], [], **sty['M5'], ms=4.5)]
fig.legend(h, ['M3(k): fixed weights, base current weights x k', 'M5(k): scheduled weights, base current weights x k'], loc='upper center', ncol=2, fontsize=8, frameon=False)
fig.tight_layout(rect=(0, 0, 1, .95)); fig.savefig('results_r2/FigR3_Pareto.pdf'); fig.savefig('results_r2/FigR3_Pareto.png', dpi=300)
