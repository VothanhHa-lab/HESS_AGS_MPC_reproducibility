"""Tables/figures for the round-1 revision from results_revision/*.csv."""
from pathlib import Path
import json
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from config import HESSConfig

R = Path(__file__).resolve().parent / "results_revision"
FIG = Path(__file__).resolve().parent.parent / "figures"
S = pd.read_csv(R / "summary_revision.csv")
extra = R / "summary_extra.csv"
if extra.exists():
    S = pd.concat([S, pd.read_csv(extra)], ignore_index=True)
c = HESSConfig()
plt.rcParams.update({"font.size": 9, "font.family": "serif", "axes.linewidth": .8, "pdf.fonttype": 42})
CY = ["WLTP", "UDDS", "HWFET", "US06"]
out = {}


def stress(r):
    return .40 * r.rms_ibat_a / 180 + .35 * r.peak_abs_ibat_a / 320 + .25 * r.di_rms_aps / 250


S["J_stress"] = S.apply(stress, axis=1)

# ---- T1: nominal 350 V, four cycles, M3 vs M5 + interventions
nom = S[S.group == "nominal350"].set_index(["cycle", "method"])
rows = []
for cy in CY:
    for m in ("M3", "M5"):
        r = nom.loc[(cy, m)]
        rows.append(dict(cycle=cy, method=m, rms=r.rms_ibat_a, peak=r.peak_abs_ibat_a, di=r.di_rms_aps,
                         Js=r.J_stress, rmse=r.vdc_rmse_v, vmax=r.vdc_max_abs_v, dE=r.terminal_sc_wh,
                         unserved=r.unserved_abs_kwh, umax=r.unserved_max_kw, u1=r.unserved_gt1kw_steps,
                         ib_clip=r.ib_clip, socb_clip=r.socb_clip, esc_clip=r.esc_clip, vdc_clip=r.vdc_clip,
                         curtail=r.sc_energy_curtail, scsat=r.sc_cmd_sat, batsat=r.bat_cmd_sat,
                         plantclip=r.plant_cmd_clip, pre=r.vdc_preclip_max_v,
                         tmean=r.solve_mean_ms, t99=r.solve_p99_ms, tmax=r.solve_max_ms, n20=r.solve_over_20ms))
T1 = pd.DataFrame(rows); T1.to_csv(R / "T1_nominal_4cycles.csv", index=False)
for cy in CY:
    a, b = T1[(T1.cycle == cy) & (T1.method == "M3")].iloc[0], T1[(T1.cycle == cy) & (T1.method == "M5")].iloc[0]
    out[f"dRMS_{cy}"] = 100 * (a.rms - b.rms) / a.rms
    out[f"dPeak_{cy}"] = 100 * (a.peak - b.peak) / a.peak
    out[f"dJs_{cy}"] = 100 * (a.Js - b.Js) / a.Js

# ---- T2: plant-only mismatch on all cycles
pm = S[S.group.isin(["rb+20", "csc-20"])][["cycle", "group", "method", "rms_ibat_a", "peak_abs_ibat_a", "vdc_rmse_v",
                                            "unserved_abs_kwh", "terminal_sc_wh_plant", "sc_energy_curtail", "ib_clip", "vdc_clip"]]
pm.to_csv(R / "T2_mismatch.csv", index=False)

# ---- T3: noise seeds
nz = S[S.group == "noise"]
rows = []
for cy in CY:
    a = nz[(nz.cycle == cy) & (nz.method == "M3")].set_index("seed").sort_index()
    b = nz[(nz.cycle == cy) & (nz.method == "M5")].set_index("seed").sort_index()
    for met in ("rms_ibat_a", "vdc_rmse_v", "peak_abs_ibat_a"):
        d = (a[met] - b[met]).to_numpy(); n = len(d)
        se = d.std(ddof=1) / np.sqrt(n); tcrit = 2.093 if n == 20 else 2.262
        rows.append(dict(cycle=cy, metric=met, n=n, M3_mean=a[met].mean(), M3_sd=a[met].std(ddof=1),
                         M5_mean=b[met].mean(), M5_sd=b[met].std(ddof=1), diff_mean=d.mean(),
                         ci_lo=d.mean() - tcrit * se, ci_hi=d.mean() + tcrit * se,
                         n_M5_better=int((d > 0).sum()), t_stat=d.mean() / se if se > 0 else np.nan))
T3 = pd.DataFrame(rows); T3.to_csv(R / "T3_noise_seeds.csv", index=False)

# ---- T4: near-boundary M5/M6 (nominal, csc-20, hill, noise seeds, margin sweep)
nb = S[S.group.isin(["near267", "near267_csc-20", "hill267", "margin"])]
nb = nb[["group", "cycle", "method", "margin", "sc_below_008", "min_soc_sc", "rms_ibat_a", "peak_abs_ibat_a",
         "vdc_rmse_v", "vdc_max_abs_v", "terminal_sc_wh", "fallback_coarse", "fallback_fine", "fallback_any",
         "unserved_abs_kwh", "sc_energy_curtail", "ib_clip", "vdc_clip", "solve_p99_ms", "solve_max_ms"]]
nb.to_csv(R / "T4_near_boundary.csv", index=False)
nn = S[S.group == "near267_noise"]
rows = []
for cy in ("WLTP", "UDDS"):
    for m in ("M5", "M6"):
        g = nn[(nn.cycle == cy) & (nn.method == m)]
        rows.append(dict(cycle=cy, method=m, n=len(g), below_mean=g.sc_below_008.mean(), below_max=g.sc_below_008.max(),
                         below_min=g.sc_below_008.min(), runs_with_below=int((g.sc_below_008 > 0).sum()),
                         minsoc_min=g.min_soc_sc.min(), rms_mean=g.rms_ibat_a.mean(), rms_sd=g.rms_ibat_a.std(ddof=1),
                         rmse_mean=g.vdc_rmse_v.mean(), fallback_mean=g.fallback_any.mean(), fallback_max=g.fallback_any.max()))
T4n = pd.DataFrame(rows); T4n.to_csv(R / "T4_near_noise.csv", index=False)

# ---- T5: retain coarse / scheduler scale / reserve ablation
ab = S[S.group.isin(["retain_coarse", "sched_scale", "no_reserve"])][["group", "cycle", "method", "sched", "rms_ibat_a",
                                                                       "peak_abs_ibat_a", "vdc_rmse_v", "terminal_sc_wh"]]
ab.to_csv(R / "T5_ablation.csv", index=False)

# ---- Frequency separation (R3)
def band_share(df, fc):
    dt = c.dt
    out_ = {}
    for col in ("p_dem_kw", "pb_kw", "psc_kw"):
        x = df[col].to_numpy() - df[col].mean()
        X = np.fft.rfft(x); f = np.fft.rfftfreq(len(x), dt)
        out_[col] = float(np.sum(np.abs(X[f >= fc]) ** 2))
    return out_["pb_kw"] / out_["p_dem_kw"], out_["psc_kw"] / out_["p_dem_kw"]


rows = []
for cy in CY:
    for m in ("M3", "M5"):
        df = pd.read_csv(R / f"nominal350_{cy}_{m}.csv.gz")
        for fc in (0.02, 0.05, 0.1):
            b, s = band_share(df, fc)
            rows.append(dict(cycle=cy, method=m, fc_hz=fc, bat_share=b, sc_share=s))
        # event windows: rapid traction rise (dP/dt>20 kW/s) and regen (P_dem<-10 kW)
        p = df.p_dem_kw.to_numpy(); dp = np.gradient(p, c.dt)
        acc = dp > 20; reg = p < -10
        rows.append(dict(cycle=cy, method=m, fc_hz=np.nan,
                         acc_sc_frac=float(df.psc_kw[acc].clip(lower=0).sum() / max(df.p_dem_kw[acc].clip(lower=0).sum(), 1e-9)),
                         regen_sc_frac=float((-df.psc_kw[reg]).clip(lower=0).sum() / max((-df.p_dem_kw[reg]).sum(), 1e-9)),
                         regen_bat_frac=float((-df.pb_kw[reg]).clip(lower=0).sum() / max((-df.p_dem_kw[reg]).sum(), 1e-9))))
FS = pd.DataFrame(rows); FS.to_csv(R / "T6_frequency_split.csv", index=False)

# ---- Lipschitz
lp = R / "lipschitz_samples.csv"
if lp.exists():
    L = pd.read_csv(lp)
    L.groupby("cycle")[["L_emp", "gap", "gap_retain", "bound"]].describe(percentiles=[.5, .95, .99]).to_csv(R / "T7_lipschitz.csv")

# ================= FIGURES =================
# Fig A: held-out cycles bars (RMS & RMSE), 4 cycles
fig, ax = plt.subplots(1, 3, figsize=(7.2, 2.4))
x = np.arange(len(CY)); w = .38
for k, (col, lab) in enumerate((("rms", "Battery current RMS (A)"), ("peak", r"max $|I_b|$ (A)"), ("rmse", r"DC-link RMSE (V)"))):
    for j, (m, colr) in enumerate((("M3", "#4d4d4d"), ("M5", "#1f6fb4"))):
        v = [T1[(T1.cycle == cy) & (T1.method == m)][col].iloc[0] for cy in CY]
        ax[k].bar(x + (j - .5) * w, v, w, label=m, color=colr)
    ax[k].set_xticks(x); ax[k].set_xticklabels(CY, fontsize=7.5); ax[k].set_ylabel(lab)
    ax[k].grid(axis="y", lw=.4, alpha=.5)
ax[0].legend(frameon=False)
fig.tight_layout(); fig.savefig(FIG / "FigR1_FourCycles.pdf"); fig.savefig(FIG / "FigR1_FourCycles.png", dpi=300); plt.close(fig)

# Fig B: noise seeds paired differences
fig, ax = plt.subplots(1, 2, figsize=(7.2, 2.5))
for k, met in enumerate(("rms_ibat_a", "vdc_rmse_v")):
    data = []
    for cy in CY:
        a = nz[(nz.cycle == cy) & (nz.method == "M3")].set_index("seed").sort_index()[met]
        b = nz[(nz.cycle == cy) & (nz.method == "M5")].set_index("seed").sort_index()[met]
        data.append((a - b).to_numpy())
    ax[k].boxplot(data, widths=.5, showfliers=False)
    for i, d in enumerate(data):
        ax[k].scatter(np.full(len(d), i + 1) + np.random.default_rng(0).uniform(-.12, .12, len(d)), d, s=6, color="#1f6fb4", zorder=3)
    ax[k].axhline(0, color="k", lw=.7, ls="--")
    ax[k].set_xticks(range(1, 5)); ax[k].set_xticklabels(CY)
    ax[k].set_ylabel(("M3 $-$ M5 battery RMS (A)" if k == 0 else "M3 $-$ M5 DC-link RMSE (V)"))
    ax[k].grid(axis="y", lw=.4, alpha=.5)
fig.tight_layout(); fig.savefig(FIG / "FigR2_NoiseSeeds.pdf"); fig.savefig(FIG / "FigR2_NoiseSeeds.png", dpi=300); plt.close(fig)

# Fig C: spectral split for M5 on WLTP and US06
fig, ax = plt.subplots(1, 2, figsize=(7.2, 2.5), sharey=True)
for k, cy in enumerate(("WLTP", "US06")):
    df = pd.read_csv(R / f"nominal350_{cy}_M5.csv.gz")
    for col, lab, colr in (("p_dem_kw", r"$P_{dem}$", "k"), ("pb_kw", r"$P_b$", "#c0392b"), ("psc_kw", r"$P_{sc}$", "#1f6fb4")):
        x_ = df[col].to_numpy() - df[col].mean()
        # Welch-type average over 1024-sample Hann windows
        nseg = 1024; hop = 512; win = np.hanning(nseg); acc = None; cnt = 0
        for s0 in range(0, len(x_) - nseg + 1, hop):
            X = np.abs(np.fft.rfft(win * x_[s0:s0 + nseg])) ** 2
            acc = X if acc is None else acc + X; cnt += 1
        f = np.fft.rfftfreq(nseg, c.dt)
        ax[k].loglog(f[1:], acc[1:] / cnt, lw=.9, label=lab, color=colr)
    ax[k].set_title(f"{cy}, M5", fontsize=9); ax[k].set_xlabel("Frequency (Hz)")
    ax[k].grid(which="both", lw=.3, alpha=.4)
ax[0].set_ylabel("PSD (arb. units)"); ax[0].legend(frameon=False)
fig.tight_layout(); fig.savefig(FIG / "FigR3_Spectrum.pdf"); fig.savefig(FIG / "FigR3_Spectrum.png", dpi=300); plt.close(fig)

# Fig D: M6 margin sweep
ms = S[(S.group == "margin") | ((S.group == "near267") & (S.method == "M6"))].copy()
ms["margin"] = ms["margin"].fillna(0.002)
fig, ax = plt.subplots(1, 3, figsize=(7.2, 2.3))
for cy, colr in (("WLTP", "#1f6fb4"), ("UDDS", "#c0392b")):
    g = ms[ms.cycle == cy].sort_values("margin")
    ax[0].plot(g.margin, g.sc_below_008, "o-", color=colr, label=cy, ms=3)
    ax[1].plot(g.margin, g.rms_ibat_a, "o-", color=colr, ms=3)
    ax[2].plot(g.margin, g.vdc_rmse_v, "o-", color=colr, ms=3)
for a_, lab in zip(ax, (r"Samples with $SOC_{sc}<0.08$", "Battery RMS (A)", "DC-link RMSE (V)")):
    a_.set_xlabel("Screening margin"); a_.set_ylabel(lab); a_.grid(lw=.4, alpha=.5)
ax[0].legend(frameon=False)
fig.tight_layout(); fig.savefig(FIG / "FigR4_MarginSweep.pdf"); fig.savefig(FIG / "FigR4_MarginSweep.png", dpi=300); plt.close(fig)

(R / "key_numbers.json").write_text(json.dumps(out, indent=2))
print(json.dumps(out, indent=2))
print(T1.round(3).to_string())
print(T3.round(4).to_string())
print(nb.round(4).to_string())
print(T4n.round(4).to_string())
print(ab.round(4).to_string())
print(FS.round(3).to_string())
print(pm.round(4).to_string())
