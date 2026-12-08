"""R2 campaign on the original simulator. Usage: python run_r2_campaign.py [--jobs N] [--only GROUP]
Groups: kf (Table 19), sweep_nom / sweep_noise / sizing (Section 5.10).
Writes one JSON line per run to results_r2/runs.jsonl (resumable)."""
import argparse, json, os
from multiprocessing import Pool
from pathlib import Path
from config import HESSConfig
from cycles import load_cycle_csv
from revision_sim import summarize
from ext_sim import simulate_ext, losses

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results_r2"; OUT.mkdir(exist_ok=True)
CYC = {"WLTP": ROOT / "WLTP.csv", "UDDS": ROOT / "UDDS.csv",
       "HWFET": ROOT / "cycles_extra/HWFET.csv", "US06": ROOT / "cycles_extra/US06.csv"}


def jobs():
    J = []
    for cy in ("WLTP", "UDDS"):
        for m in ("M5", "M6"):
            for kf in (False, True):
                for s in range(1, 11):  # same seeds as Table 15 (M6_NOISE_SEEDS of R1)
                    J.append(dict(group="kf", cycle=cy, method=m, v0=267.0, seed=s, kf=kf, k=1.0))
    for cy in ("WLTP", "UDDS", "HWFET", "US06"):
        for m in ("M3", "M5"):
            for k in (1.0, 1.5, 2.0, 3.0):
                J.append(dict(group="sweep_nom", cycle=cy, method=m, v0=350.0, k=k))
    for cy in ("WLTP", "UDDS"):
        for m in ("M3", "M5"):
            for k in (1.0, 2.0, 3.0):
                for s in range(1, 21):  # same seeds as Table 9 (NOISE_SEEDS of R1)
                    J.append(dict(group="sweep_noise", cycle=cy, method=m, v0=350.0, seed=s, k=k))
    for cy in ("WLTP", "UDDS"):
        for m in ("M3", "M5"):
            for tag, kw in (("cdc0.018", dict(cdc_f=0.018)), ("cdc0.0018", dict(cdc_f=0.0018)),
                            ("csc73.3", dict(sc_cap_f=220.0 / 3))):
                J.append(dict(group="sizing", cycle=cy, method=m, v0=350.0, k=1.0, tag=tag, mod=kw))
    return J


def key(j):
    return "|".join(str(j.get(x)) for x in ("group", "cycle", "method", "seed", "kf", "k", "tag"))


def run(j):
    c = HESSConfig(sc_v0=j["v0"])
    c = c.modified(w_i=j["k"] * c.w_i, w_di=j["k"] * c.w_di, **j.get("mod", {}))
    cy = load_cycle_csv(CYC[j["cycle"]], dt=c.dt)
    df = simulate_ext(cy, j["method"], c, c, noise_seed=j.get("seed"), kf=j.get("kf", False))
    s = summarize(df, c, j["v0"]); s.update(losses(df, c))
    s["n_plant_events"] = int(s["plant_cmd_clip"] + s["ib_clip"] + s["socb_clip"] + s["esc_clip"] + s["vdc_clip"])
    out = dict(j); out.pop("mod", None); out.update(s); out["key"] = key(j)
    with open(OUT / "runs.jsonl", "a") as f:
        f.write(json.dumps(out) + "\n")
    return out["key"]


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--jobs", type=int, default=2); ap.add_argument("--only"); ap.add_argument("--skip")
    a = ap.parse_args()
    done = set()
    if (OUT / "runs.jsonl").exists():
        done = {json.loads(l)["key"] for l in open(OUT / "runs.jsonl")}
    J = [j for j in jobs() if key(j) not in done and (a.only is None or j["group"] == a.only) and (a.skip is None or j["group"] != a.skip)]
    print(len(J), "jobs to run", flush=True)
    with Pool(a.jobs) as p:
        for k in p.imap_unordered(run, J):
            print(k, flush=True)
