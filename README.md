# Reproducibility package — Activation-grade-scheduled predictive control for battery–supercapacitor EV energy management

Vo Thanh Ha, Nguyen Van Hai, Vo Quang Vinh, Nguyen Duy Trung. Version 1.0 (December 2026).
Accompanies the manuscript submitted to *Scientific Reports* (second revision). Repository: https://github.com/VothanhHa-lab/HESS_AGS_MPC_reproducibility (clone: `gh repo clone VothanhHa-lab/HESS_AGS_MPC_reproducibility` or `git clone https://github.com/VothanhHa-lab/HESS_AGS_MPC_reproducibility.git`). An archived Zenodo DOI will be added to `CITATION.cff` with release v1.0.

All results in the paper come from reduced-order simulation. Nothing here is measured hardware data.

## Contents

| Folder | What it holds | Paper items |
|---|---|---|
| `1_original_simulator_V12/` | Original simulator and controllers (M1–M6): `config.py`, `plant.py`, `vehicle.py`, `cycles.py`, `fuzzy.py` (activation-grade scheduler), `mpc.py`, `mpc_m6.py`, `controllers*.py`, `simulate.py`, campaign scripts; WLTP/UDDS inputs; per-step outputs (`results_verified/`, `results_full/`, gzipped) | Nominal M1–M5 comparison, plant-mismatch runs and the M6 near-boundary runs of the original submission |
| `2_revision_R1/` | First-revision campaign on the same equations: `revision_sim.py` (instrumented copy of the V12 predictor, controller and plant; `check_reproduction.py` confirms identity), held-out HWFET/US06 cycles (`cycles_extra/`), mismatch, 20-seed noise, near-boundary, margin and Lipschitz studies; per-step outputs and summaries in `results_revision/` | First revision: held-out cycles, 20-seed noise, near-boundary extensions, margin sweep, solve times |
| `3_revision_R2/` | Second-revision runs on the original simulator: `ext_sim.py` (adds only the SC-energy Kalman filter, the base-weight scale and loss bookkeeping), `run_r2_campaign.py` (364 runs), `analyze_r2.py`, `make_fig9_fig11.py`; all run summaries in `results_r2/all_runs.jsonl` | Section 5.10 (Fig. 14, Tables 17–18), Table 19, Figs. 9 and 11 |
| `4_crosscheck_matlab_python/` | Independent MATLAB/Simulink and Python re-implementation written from the paper's equations to cross-check the simulator (not used for any reported number); Simulink builder, noise sequences, earlier sweep | Cross-check only |

Driving cycles: WLTP and UDDS (frozen inputs of the original study) and HWFET and US06 converted from the NREL FASTSim cycle library (`fastsim-2` branch, commit 63808be8d09cb191047b536a2b9b7f883dbbd0c3). SHA-256 checksums of every file are in `CHECKSUMS.sha256`.

## Reproduce

Python ≥ 3.10 with NumPy and pandas (tested: Python 3.13 / NumPy 2.5.3 / pandas 3.0.5, and Python 3.10 / NumPy 2.2.6 / pandas 2.3.3 — identical results); SciPy and Matplotlib for the analysis scripts.

```
sh make_workdir.sh          # builds ./run with V12 + R1 + R2 files side by side
cd run
python3 check_reproduction.py                    # R1 code reproduces the V12 results
python3 run_revision_campaign.py --jobs 4        # first-revision campaign (258 runs)
python3 analyze_revision.py && python3 make_tex_tables.py
python3 run_r2_campaign.py --jobs 4              # second-revision campaign (364 runs, resumable)
python3 analyze_r2.py                            # Tables 17-19, Fig. 14
python3 make_fig9_fig11.py                       # Figs. 9 and 11 from results_full/
```

Run time: about 10–35 s per cycle run on one core. Noise: `numpy.random.default_rng(seed)`, draws per step in the order SOC_b, V_sc, V_dc, P_dem with σ = 0.002, 1 V, 0.7 V, 1 kW; seeds 1–20 (Table 9, Section 5.10) and 1–10 (Tables 15 and 19).

## Licences

Code: MIT (`LICENSE`). Data and outputs: CC BY 4.0 (`LICENSE-DATA`).
