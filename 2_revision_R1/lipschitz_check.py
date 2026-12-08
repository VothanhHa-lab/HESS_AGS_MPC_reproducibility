"""Empirical Lipschitz constant and coarse-to-fine resolution gap (Reviewer 2, Q4).

At every 20th controller call of a nominal M5 run, the unscreened horizon cost
J(u) is evaluated on a dense grid of 4001 battery-power commands over the same
admissible interval.  We record
  L_emp  = max |J(u_{i+1}) - J(u_i)| / du     (dense finite-difference slope)
  gap    = J(u_f) - min_dense J               (actual sub-optimality of the search)
  bound  = L_emp/2 (h + delta)               (Proposition 1 with L = L_emp)
Since L_emp is a sampled slope, it is an estimate and not a certified constant.
"""
import sys
import numpy as np
import pandas as pd
import revision_sim as rs
from config import HESSConfig
from cycles import load_cycle_csv

REC = []
_orig = rs.search
_count = {"n": 0}


def hooked(p_dem, dp, state, prev_pb, weights, c, margin=None, retain_coarse=False, info=None):
    u, J = _orig(p_dem, dp, state, prev_pb, weights, c, margin, retain_coarse, info)
    _count["n"] += 1
    if _count["n"] % 20 == 0:
        lo, hi = rs.command_interval(weights, c)
        grid = np.linspace(lo, hi, 4001)
        Jd, _ = rs.evaluate_candidates(grid, p_dem, dp, state, prev_pb, weights, c, None)
        du = grid[1] - grid[0]
        slope = np.abs(np.diff(Jd)) / du
        h = (hi - lo) / (c.n_candidates - 1)
        span = max(c.mpc_fine_span_coarse_steps * h, 0.25)
        delta = 2 * span / (c.mpc_fine_candidates - 1)
        # retained-coarse alternative
        u_r, J_r = _orig(p_dem, dp, state, prev_pb, weights, c, None, True, {})
        REC.append(dict(L_emp=float(slope.max()), L_med=float(np.median(slope)), J_dense=float(Jd.min()),
                        J_f=float(J), J_retain=float(J_r), gap=float(J - Jd.min()), gap_retain=float(J_r - Jd.min()),
                        h=h, delta=delta, bound=float(slope.max() / 2 * (h + delta)),
                        u_f=u, u_dense=float(grid[np.argmin(Jd)]), penalty_active=bool(Jd.min() > 1.0)))
    return u, J


rs.search = hooked
if __name__ == "__main__":
    rows = []
    for cy in ("WLTP", "UDDS"):
        REC.clear(); _count["n"] = 0
        cfg = HESSConfig()
        rs.simulate(load_cycle_csv(f"{cy}.csv", dt=.1), "M5", cfg)
        d = pd.DataFrame(REC); d["cycle"] = cy; rows.append(d)
        print(cy, len(d), flush=True)
    d = pd.concat(rows)
    d.to_csv("results_revision/lipschitz_samples.csv", index=False)
    g = d.groupby("cycle")
    print(g[["L_emp", "gap", "gap_retain", "bound"]].describe(percentiles=[.5, .95, .99]).T.to_string())
