"""Regenerate Figs. 9 and 11 (Fig13_M6_KPI, Fig16_M6_Vdc) from the original per-step logs in
results_full/ (V12 pipeline, Vsc(0)=267 V) with the revised labels. KPIs are recomputed from the logs
Crossing count as in run_comparison.py: SOC_sc < 0.08 - 1e-6.
and checked against results_full/summary.csv."""
import numpy as np, pandas as pd, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 10, "pdf.fonttype": 42,
                     "axes.spines.top": False, "axes.spines.right": False})
C = {"M5": "#b5473f", "M6": "#155e82"}
S = pd.read_csv("results_full/summary.csv")
D = {(c, m): pd.read_csv(f"results_full/{c}_267_{m}.csv") for c in ("WLTP", "UDDS") for m in ("M5", "M6")}
K = {}
for (c, m), d in D.items():
    k = dict(n=int((d.SOC_sc < 0.08 - 1e-6).sum()), rms=float(np.sqrt(np.mean(d.I_bat_A ** 2))),
             rmse=float(np.sqrt(np.mean((d.Vdc_V - 650.0) ** 2))))
    r = S[(S.cycle == c) & (S.method == m)].iloc[0]
    assert k["n"] == r.operating_sc_violation_steps and abs(k["rms"] - r.rms_bat_a) < 1e-9 and abs(k["rmse"] - r.vdc_rmse_v) < 1e-9, (c, m, k)
    K[(c, m)] = k
fig, ax = plt.subplots(1, 3, figsize=(10, 3.0))
titles = [("n", "Samples with SC SOC < 0.08", "{:.0f}"), ("rms", "Battery-current RMS (A)", "{:.2f}"),
          ("rmse", "DC-link RMSE (V)", "{:.2f}")]
x = np.arange(2); w = 0.36
for a, (key, t, fmt) in zip(ax, titles):
    for j, m in enumerate(("M5", "M6")):
        v = [K[(c, m)][key] for c in ("WLTP", "UDDS")]
        b = a.bar(x + (j - .5) * w, v, w, color=C[m], label=m)
        for xi, vi in zip(x + (j - .5) * w, v):
            a.annotate(fmt.format(vi), (xi, vi), textcoords="offset points", xytext=(0, 2), ha="center", fontsize=8.5)
    a.set_xticks(x, ["WLTP", "UDDS"]); a.set_title(t, fontsize=10.5); a.grid(axis="y", alpha=.3); a.margins(y=.12)
ax[0].legend(frameon=True, fontsize=9)
fig.tight_layout(); fig.savefig("Fig13_M6_KPI.pdf"); fig.savefig("Fig13_M6_KPI.png", dpi=300)
fig, ax = plt.subplots(2, 1, figsize=(8, 5.0))
for a, c in zip(ax, ("WLTP", "UDDS")):
    for m, lw in (("M5", 1.4), ("M6", 1.0)):
        d = D[(c, m)]; a.plot(d.time_s, d.Vdc_V, color=C[m], lw=lw, label=m)
    a.axhline(650, color="k", ls="--", lw=.9, label="Reference")
    a.set_title(c, loc="left", fontsize=10.5); a.set_ylabel("DC-link voltage (V)"); a.grid(alpha=.3)
    a.legend(ncol=3, fontsize=9, loc="lower left" if c == "WLTP" else "upper right")
ax[1].set_xlabel("Time (s)")
fig.tight_layout(); fig.savefig("Fig16_M6_Vdc.pdf"); fig.savefig("Fig16_M6_Vdc.png", dpi=300)
for k, v in K.items(): print(k, v)
