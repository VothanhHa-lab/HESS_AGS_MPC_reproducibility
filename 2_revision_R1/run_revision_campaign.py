"""Reviewer-requested revision campaign (R1-R3, round 1).

Usage: python run_revision_campaign.py [--jobs N]
Outputs: results_revision/summary_revision.csv and per-step CSV.GZ files.
Cycles: WLTP.csv, UDDS.csv (frozen inputs) and cycles_extra/HWFET.csv,
cycles_extra/US06.csv (converted from NREL FASTSim fastsim-2 branch,
commit 63808be8d09cb191047b536a2b9b7f883dbbd0c3, resources/cycles).
"""
import argparse, hashlib, json, os, platform
from multiprocessing import Pool
from pathlib import Path
import numpy as np
import pandas as pd
from config import HESSConfig
from cycles import load_cycle_csv
from revision_sim import simulate, summarize

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results_revision"; OUT.mkdir(exist_ok=True)
CYCLES = {"WLTP": ROOT / "WLTP.csv", "UDDS": ROOT / "UDDS.csv",
          "HWFET": ROOT / "cycles_extra/HWFET.csv", "US06": ROOT / "cycles_extra/US06.csv"}
NOISE_SEEDS = list(range(1, 21))
M6_NOISE_SEEDS = list(range(1, 11))


def jobs():
    J = []
    for cy in CYCLES:
        for m in ("M3", "M5"):
            J.append(dict(group="nominal350", cycle=cy, method=m, v0=350.0, save=True))
            J.append(dict(group="rb+20", cycle=cy, method=m, v0=350.0, plant="rb"))
            J.append(dict(group="csc-20", cycle=cy, method=m, v0=350.0, plant="csc"))
            for s in NOISE_SEEDS:
                J.append(dict(group="noise", cycle=cy, method=m, v0=350.0, seed=s))
        J.append(dict(group="retain_coarse", cycle=cy, method="M5", v0=350.0, retain=True))
        for m in ("M5", "M6"):
            J.append(dict(group="near267", cycle=cy, method=m, v0=267.0, save=True))
    for cy in ("WLTP", "US06"):
        for m in ("M5", "M6"):
            J.append(dict(group="hill267", cycle=cy, method=m, v0=267.0, grade="hill_10pct", save=True))
    for cy in ("WLTP", "UDDS"):
        for mg in (0.0, 0.001, 0.005, 0.010):
            J.append(dict(group="margin", cycle=cy, method="M6", v0=267.0, margin=mg))
        for m in ("M5", "M6"):
            J.append(dict(group="near267_csc-20", cycle=cy, method=m, v0=267.0, plant="csc"))
            for s in M6_NOISE_SEEDS:
                J.append(dict(group="near267_noise", cycle=cy, method=m, v0=267.0, seed=s))
        for sc in (0.0, 0.5, 1.5):
            J.append(dict(group="sched_scale", cycle=cy, method="M5", v0=350.0, sched=sc))
    return J


def run(job):
    cfg = HESSConfig(sc_v0=job["v0"])
    plant = cfg
    if job.get("plant") == "rb":
        plant = cfg.modified(battery_r0_ohm=1.2 * cfg.battery_r0_ohm)
    elif job.get("plant") == "csc":
        plant = cfg.modified(sc_cap_f=0.8 * cfg.sc_cap_f)
    cy = load_cycle_csv(CYCLES[job["cycle"]], dt=cfg.dt)
    df = simulate(cy, job["method"], cfg, plant, noise_seed=job.get("seed"), margin=job.get("margin"),
                  retain_coarse=job.get("retain", False), grade_scenario=job.get("grade", "nominal"),
                  sched_scale=job.get("sched"))
    s = summarize(df, cfg, job["v0"])
    # Plant-capacitance runs: energy computed with plant capacitance.
    s["terminal_sc_wh_plant"] = float(.5 * plant.sc_cap_f * (df.vsc_v.iloc[-1] ** 2 - job["v0"] ** 2) / 3600)
    if job.get("save"):
        name = f"{job['group']}_{job['cycle']}_{job['method']}.csv.gz"
        df.to_csv(OUT / name, index=False, compression="gzip")
    out = {k: v for k, v in job.items() if k != "save"}
    out.update(s)
    print(json.dumps({k: out[k] for k in ("group", "cycle", "method")}), round(s["rms_ibat_a"], 4), flush=True)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--jobs", type=int, default=os.cpu_count())
    a = ap.parse_args()
    J = jobs()
    # longest first for load balance
    order = {"WLTP": 0, "UDDS": 1, "HWFET": 2, "US06": 3}
    J.sort(key=lambda j: order[j["cycle"]])
    with Pool(a.jobs) as p:
        res = p.map(run, J, chunksize=1)
    pd.DataFrame(res).to_csv(OUT / "summary_revision.csv", index=False)
    man = {k: hashlib.sha256(Path(v).read_bytes()).hexdigest() for k, v in CYCLES.items()}
    man["host"] = platform.processor() or platform.machine()
    man["python"] = platform.python_version(); man["numpy"] = np.__version__
    (OUT / "MANIFEST.json").write_text(json.dumps(man, indent=2))
    print("DONE", len(res))
