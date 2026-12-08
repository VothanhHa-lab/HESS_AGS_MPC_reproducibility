from pathlib import Path
import numpy as np
import pandas as pd


def _standardize_cycle(df):
    cols = {str(c).lower().strip(): c for c in df.columns}
    tcol = next((cols[k] for k in cols if k in {"time_s","time","t","seconds","sec"}), None)
    vcol = next((cols[k] for k in cols if k in {"speed_kmh","speed","vehicle_speed_kmh","velocity_kmh"}), None)
    if tcol is None or vcol is None:
        raise ValueError("Cycle CSV must contain time_s and speed_kmh (or aliases).")
    out = pd.DataFrame({"time_s": pd.to_numeric(df[tcol]), "speed_kmh": pd.to_numeric(df[vcol])})
    return out.dropna().drop_duplicates("time_s").sort_values("time_s").reset_index(drop=True)


def load_cycle_csv(path, dt=0.1):
    df = _standardize_cycle(pd.read_csv(Path(path)))
    t = np.arange(float(df.time_s.iloc[0]), float(df.time_s.iloc[-1]) + 0.5*dt, dt)
    v = np.interp(t, df.time_s.to_numpy(float), df.speed_kmh.to_numpy(float))
    return pd.DataFrame({"time_s": t-t[0], "speed_kmh": v})


def _make_profile(duration_s, cap_kmh, seed, stop_probability, knot_s=12):
    rng = np.random.default_rng(seed)
    tk = np.arange(0, duration_s + knot_s, knot_s, dtype=float)
    n = len(tk)
    raw = np.empty(n)
    raw[0] = 0.0
    target = 0.0
    for i in range(1, n):
        if rng.random() < stop_probability:
            target = 0.0
        else:
            # Correlated target speeds with occasional higher-speed excursions.
            target = 0.58*target + 0.42*rng.uniform(0.15*cap_kmh, cap_kmh)
            if rng.random() < 0.10:
                target = rng.uniform(0.75*cap_kmh, cap_kmh)
        raw[i] = np.clip(target, 0, cap_kmh)
    raw[-1] = 0.0
    t = np.arange(0, duration_s+1, 1.0)
    v = np.interp(t, tk, raw)
    # Smooth the trace without scipy. Preserve stops after smoothing.
    kernel = np.ones(7)/7.0
    v = np.convolve(v, kernel, mode="same")
    v[v < 1.0] = 0.0
    return t, np.clip(v, 0, cap_kmh)


def generate_wltp_surrogate():
    """Deterministic WLTP-like engineering surrogate, NOT an official WLTC trace."""
    durations = [589, 433, 455, 323]
    caps = [56.5, 76.6, 97.4, 131.3]
    stops = [0.22, 0.12, 0.06, 0.025]
    tt=[]; vv=[]; offset=0
    for j,(dur,cap,sp) in enumerate(zip(durations,caps,stops)):
        t,v = _make_profile(dur, cap, 100+j, sp, knot_s=11 if j<2 else 15)
        if j:
            t=t[1:]; v=v[1:]
        tt.append(t+offset); vv.append(v); offset += dur
    return pd.DataFrame({"time_s": np.concatenate(tt), "speed_kmh": np.concatenate(vv)})


def generate_udds_surrogate():
    """Deterministic UDDS-like urban engineering surrogate, NOT the EPA UDDS trace."""
    t,v = _make_profile(1369, 91.2, 222, 0.26, knot_s=9)
    # Urban cycle: suppress sustained very-high speed content.
    v = np.minimum(v, 75 + 8*np.sin(2*np.pi*t/350.0))
    v = np.maximum(v, 0)
    return pd.DataFrame({"time_s":t, "speed_kmh":v})


def create_surrogate_cycle_files(folder="cycles"):
    folder=Path(folder); folder.mkdir(parents=True, exist_ok=True)
    a=generate_wltp_surrogate(); b=generate_udds_surrogate()
    a.to_csv(folder/"WLTP_SURROGATE.csv", index=False)
    b.to_csv(folder/"UDDS_SURROGATE.csv", index=False)
    return a,b
