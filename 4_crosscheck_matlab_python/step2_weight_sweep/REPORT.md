# Step 2 simulation campaign — M3 (fixed-weight MPC) vs M5 (activation-grade-scheduled MPC)

**Provenance.** All numbers come from the independent Python re-implementation
(`/home/claude/hess/python_ref/hess_ref.py`, unmodified), **not** from the authors' original code.
Runner: `run1.py` (one run per JSON in `runs/`), tables: `analyze.py`, figure: `fig.py`.
k scales both `wI0` and `wdI0`. dt = 0.1 s. Loss definitions as specified (battery ohmic Rb·Ib², converter
P(1/η−1) for P≥0 and −P(1−η) for P<0, η_b = η_sc = 0.97). Existing `pareto_*.json` (16 runs) were re-run and
reproduced bit-for-bit (differences ≤ 1e-14), so all E1 runs here carry the full KPI set.
Note: the four E1 cycles ran fast (US06 ≈ 6 s, HWFET ≈ 8 s, UDDS ≈ 14 s, WLTP ≈ 20 s per run), so the whole
campaign (204 runs, 2 parallel workers) completed; nothing is missing.

## E1 — weight sweep, nominal, no noise
| cycle   | method   |   k |   Ib_rms |   Ib_peak |   Vdc_rmse |   loss_b_Wh |   loss_cb_Wh |   loss_cs_Wh |   loss_tot_Wh |   thr_sc_Wh |   thr_b_Ah |   N_puns_1kW |   Nclip |
|:--------|:---------|----:|---------:|----------:|-----------:|------------:|-------------:|-------------:|--------------:|------------:|-----------:|-------------:|--------:|
| US06    | M3       | 1   |   35.38  |    113.2  |     1.603  |      12.52  |        91.43 |        60.26 |        164.2  |      1979   |      4.697 |          125 |       0 |
| US06    | M3       | 1.5 |   33.39  |     99.7  |     1.558  |      11.15  |        87.35 |        61.59 |        160.1  |      2023   |      4.489 |          126 |       0 |
| US06    | M3       | 2   |   32.05  |     90    |     1.523  |      10.27  |        84.92 |        63.36 |        158.6  |      2081   |      4.365 |          127 |       0 |
| US06    | M3       | 3   |   30.14  |     77.65 |     1.487  |       9.086 |        80.97 |        66.41 |        156.5  |      2181   |      4.164 |          135 |       0 |
| US06    | M5       | 1   |   33.19  |     90.82 |     1.609  |      11.02  |        87.65 |        67.42 |        166.1  |      2214   |      4.504 |          445 |       0 |
| US06    | M5       | 1.5 |   31.38  |     85.01 |     1.633  |       9.845 |        83.93 |        70.51 |        164.3  |      2316   |      4.314 |          627 |       0 |
| US06    | M5       | 2   |   30.15  |     79.17 |     1.67   |       9.091 |        81.13 |        72.95 |        163.2  |      2396   |      4.172 |          775 |       0 |
| US06    | M5       | 3   |   28.58  |     74.04 |     1.744  |       8.168 |        77.19 |        76.37 |        161.7  |      2508   |      3.971 |         1003 |       0 |
| HWFET   | M3       | 1   |   19.15  |     41.51 |     0.2305 |       4.675 |        70.28 |        23.97 |         98.92 |       787.5 |      3.614 |            0 |       0 |
| HWFET   | M3       | 1.5 |   18.78  |     39.21 |     0.2102 |       4.497 |        69.85 |        24.12 |         98.47 |       792.3 |      3.592 |            0 |       0 |
| HWFET   | M3       | 2   |   18.52  |     38.46 |     0.198  |       4.372 |        69.53 |        24.83 |         98.73 |       815.6 |      3.576 |            0 |       0 |
| HWFET   | M3       | 3   |   18.14  |     36.95 |     0.1855 |       4.197 |        69.03 |        26.25 |         99.47 |       862.2 |      3.55  |            0 |       0 |
| HWFET   | M5       | 1   |   18.96  |     39.96 |     0.2343 |       4.586 |        70.09 |        24.81 |         99.48 |       814.9 |      3.604 |            0 |       0 |
| HWFET   | M5       | 1.5 |   18.61  |     39.2  |     0.2362 |       4.415 |        69.71 |        25.52 |         99.65 |       838.4 |      3.585 |            0 |       0 |
| HWFET   | M5       | 2   |   18.35  |     37.72 |     0.2434 |       4.295 |        69.39 |        26.43 |        100.1  |       868.4 |      3.568 |            3 |       0 |
| HWFET   | M5       | 3   |   17.98  |     35.47 |     0.2631 |       4.12  |        68.81 |        28.33 |        101.2  |       930.6 |      3.539 |           11 |       0 |
| UDDS    | M3       | 1   |   10.82  |     56.86 |     0.2121 |       2.669 |        50.9  |        55.91 |        109.5  |      1836   |      2.608 |            0 |       0 |
| UDDS    | M3       | 1.5 |   10.14  |     48.87 |     0.1986 |       2.345 |        47.63 |        55.17 |        105.1  |      1812   |      2.442 |            0 |       0 |
| UDDS    | M3       | 2   |    9.725 |     46.63 |     0.1912 |       2.158 |        45.93 |        55.35 |        103.4  |      1818   |      2.356 |            0 |       0 |
| UDDS    | M3       | 3   |    9.168 |     42.15 |     0.1851 |       1.918 |        43.45 |        55.94 |        101.3  |      1837   |      2.23  |            0 |       0 |
| UDDS    | M5       | 1   |   10.45  |     52.41 |     0.223  |       2.49  |        49.49 |        56.71 |        108.7  |      1862   |      2.537 |            9 |       0 |
| UDDS    | M5       | 1.5 |    9.864 |     48.66 |     0.2256 |       2.22  |        46.99 |        56.76 |        106    |      1864   |      2.41  |           13 |       0 |
| UDDS    | M5       | 2   |    9.452 |     45.52 |     0.2299 |       2.039 |        44.86 |        57.17 |        104.1  |      1878   |      2.302 |           17 |       0 |
| UDDS    | M5       | 3   |    8.969 |     39.9  |     0.2389 |       1.835 |        42.87 |        58.05 |        102.8  |      1906   |      2.201 |           21 |       0 |
| WLTP    | M3       | 1   |   19.39  |     76.05 |     0.2502 |      11.28  |       117.1  |        78.49 |        206.9  |      2578   |      6.024 |            0 |       0 |
| WLTP    | M3       | 1.5 |   18.75  |     73.81 |     0.2251 |      10.55  |       112.1  |        78.66 |        201.3  |      2583   |      5.769 |            0 |       0 |
| WLTP    | M3       | 2   |   18.34  |     71.55 |     0.2094 |      10.09  |       109.5  |        80.17 |        199.7  |      2633   |      5.635 |            0 |       0 |
| WLTP    | M3       | 3   |   17.74  |     68.54 |     0.1926 |       9.439 |       105.7  |        83.38 |        198.5  |      2738   |      5.442 |            0 |       0 |
| WLTP    | M5       | 1   |   18.93  |     73.8  |     0.2498 |      10.75  |       114.4  |        81.41 |        206.6  |      2674   |      5.885 |            5 |       0 |
| WLTP    | M5       | 1.5 |   18.34  |     71.54 |     0.2456 |      10.09  |       110.2  |        83.29 |        203.6  |      2736   |      5.67  |           15 |       0 |
| WLTP    | M5       | 2   |   17.95  |     69.7  |     0.2501 |       9.661 |       107.6  |        85.82 |        203.1  |      2819   |      5.541 |           30 |       0 |
| WLTP    | M5       | 3   |   17.38  |     65.49 |     0.2642 |       9.066 |       104.8  |        89.84 |        203.7  |      2951   |      5.399 |           57 |       0 |

Figure: `fig_pareto.pdf` / `fig_pareto.png` (x = DC-link RMSE, y = battery-current RMS).

## E2 — measurement noise (seeds 1–20, paired), mean [95 % t-CI]
Noise as implemented in the re-implementation: σ = 0.002 SOC_b, 1 V V_sc, 0.7 V V_dc, 1 kW P_dem on the controller's
measurements; Vdc_rmse is computed on the true plant V_dc.
| cycle   | config   | Ib_peak              | Ib_rms               | Vdc_rmse             | loss_tot_Wh          |
|:--------|:---------|:---------------------|:---------------------|:---------------------|:---------------------|
| UDDS    | M3_k1    | 64.79 [62.84, 66.74] | 13.5 [13.44, 13.56]  | 1.438 [1.434, 1.442] | 147.1 [146.6, 147.7] |
| UDDS    | M3_k2    | 55.06 [53.68, 56.43] | 11.25 [11.21, 11.28] | 1.381 [1.377, 1.384] | 130.7 [130.3, 131.1] |
| UDDS    | M5_k1    | 57.18 [55.65, 58.7]  | 11.98 [11.94, 12.03] | 1.357 [1.354, 1.361] | 137.6 [137.2, 138.1] |
| UDDS    | M5_k2    | 48.59 [47.41, 49.77] | 10.04 [10.01, 10.06] | 1.303 [1.299, 1.307] | 123.7 [123.3, 124]   |
| WLTP    | M3_k1    | 91.09 [89.24, 92.95] | 20.87 [20.82, 20.92] | 1.486 [1.481, 1.49]  | 254.3 [253.4, 255.2] |
| WLTP    | M3_k2    | 83.03 [81.66, 84.39] | 19.01 [18.98, 19.03] | 1.434 [1.43, 1.437]  | 232.6 [232.1, 233.1] |
| WLTP    | M5_k1    | 84.63 [82.8, 86.45]  | 19.52 [19.5, 19.55]  | 1.408 [1.405, 1.412] | 242.5 [241.9, 243.2] |
| WLTP    | M5_k2    | 76.7 [75.19, 78.21]  | 17.98 [17.96, 18]    | 1.358 [1.355, 1.362] | 226.8 [226.5, 227.1] |

Paired differences (first − second), mean [95 % CI] (number of seeds out of 20 where the first, i.e. M5, is lower = better):
| cycle   | config    | Ib_peak                         | Ib_rms                            | Vdc_rmse                              | loss_tot_Wh                     |
|:--------|:----------|:--------------------------------|:----------------------------------|:--------------------------------------|:--------------------------------|
| UDDS    | M5k1-M3k1 | -7.61 [-9.675, -5.545] (19/20)  | -1.518 [-1.543, -1.492] (20/20)   | -0.08044 [-0.08168, -0.0792] (20/20)  | -9.502 [-9.761, -9.243] (20/20) |
| UDDS    | M5k1-M3k2 | +2.121 [+0.7186, +3.523] (4/20) | +0.7378 [+0.7258, +0.7499] (0/20) | -0.02334 [-0.02438, -0.0223] (20/20)  | +6.922 [+6.78, +7.063] (0/20)   |
| UDDS    | M5k2-M3k2 | -6.471 [-8.197, -4.745] (20/20) | -1.209 [-1.223, -1.196] (20/20)   | -0.07752 [-0.07839, -0.07666] (20/20) | -7.039 [-7.221, -6.856] (20/20) |
| WLTP    | M5k1-M3k1 | -6.463 [-8.525, -4.402] (19/20) | -1.348 [-1.37, -1.325] (20/20)    | -0.07705 [-0.07824, -0.07587] (20/20) | -11.8 [-12.24, -11.35] (20/20)  |
| WLTP    | M5k1-M3k2 | +1.603 [+0.3284, +2.878] (5/20) | +0.5173 [+0.5073, +0.5274] (0/20) | -0.02515 [-0.02611, -0.0242] (20/20)  | +9.917 [+9.718, +10.12] (0/20)  |
| WLTP    | M5k2-M3k2 | -6.325 [-7.72, -4.93] (20/20)   | -1.026 [-1.039, -1.013] (20/20)   | -0.07513 [-0.07676, -0.0735] (20/20)  | -5.826 [-6.101, -5.551] (20/20) |

## E3 — sensitivity (nominal, k = 1)
Baseline rows are `Cdc0.18_base` (= E1 k=1). Vdc is clipped by the plant at 0.8/1.2·V_ref = 520/780 V; `Nclip` counts all clip events (DC-link, battery, SC).
| cycle   | method   | extra        |   Ib_rms |   Ib_peak |   Vdc_rmse |   dV_pre |   Vdc_min |   Vdc_max |   Nclip |   N_puns_1kW |   Puns_int_kWh |   min_SOCsc |    dEsc_Wh |   loss_tot_Wh |
|:--------|:---------|:-------------|---------:|----------:|-----------:|---------:|----------:|----------:|--------:|-------------:|---------------:|------------:|-----------:|--------------:|
| UDDS    | M3       | Cdc0.0018    |   143.6  |    217.5  |   109.8    | 1951     |     520   |     780   |   36436 |         6359 |        3.093   |    0.6145   |  1049      |       2380    |
| UDDS    | M3       | Cdc0.018     |   136.1  |    204.4  |    53.71   |  650     |     520   |     780   |   23865 |        11744 |        3.313   |    0.6156   |  1146      |       2292    |
| UDDS    | M3       | Cdc0.18_base |    10.82 |     56.86 |     0.2121 |    1.343 |     648.7 |     651   |       0 |            0 |        0.01844 |    0.6022   |     1.353  |        109.5  |
| UDDS    | M3       | Csc73.3      |    13.57 |     66.39 |     0.5035 |    4.381 |     645.8 |     654.4 |       0 |          108 |        0.04261 |    0.6074   |     3.675  |        100.8  |
| UDDS    | M5       | Cdc0.0018    |   143.8  |    217.6  |   109.9    | 1949     |     520   |     780   |   36650 |         6269 |        3.06    |    0.6145   |  1049      |       2390    |
| UDDS    | M5       | Cdc0.018     |   145.2  |    205.8  |    33.95   |  650     |     520   |     780   |   25774 |        10819 |        1.643   |    0.6156   |  1146      |       2479    |
| UDDS    | M5       | Cdc0.18_base |    10.45 |     52.41 |     0.223  |    2.671 |     648.8 |     652.5 |       0 |            9 |        0.02176 |    0.5995   |     0.7966 |        108.7  |
| UDDS    | M5       | Csc73.3      |    13.38 |     65.89 |     0.5004 |    5.531 |     646.9 |     655.3 |       0 |          106 |        0.04386 |    0.6056   |     3.792  |         99.43 |
| WLTP    | M3       | Cdc0.0018    |   132.8  |    219.2  |   113.6    | 1931     |     520   |     780   |   43112 |         9525 |        6.761   |    0        | -1833      |       2788    |
| WLTP    | M3       | Cdc0.018     |   138.5  |    198.8  |    57.11   |  650     |     520   |     780   |   25997 |        15221 |        4.878   |    0.4266   |  1146      |       3086    |
| WLTP    | M3       | Cdc0.18_base |    19.39 |     76.05 |     0.2502 |    1.605 |     648.5 |     651.2 |       0 |            0 |        0.02463 |    0.5999   |    13.43   |        206.9  |
| WLTP    | M3       | Csc73.3      |    21.31 |     79.8  |     0.5198 |    5.074 |     645.6 |     655   |       0 |          126 |        0.05379 |    0.6067   |     2.701  |        187    |
| WLTP    | M5       | Cdc0.0018    |   132.7  |    218.8  |   113.7    | 1930     |     520   |     780   |   43157 |         9570 |        6.843   |    0.008218 | -1809      |       2788    |
| WLTP    | M5       | Cdc0.018     |   146.6  |    199.3  |    42.8    |  650     |     520   |     780   |   28581 |        14053 |        3.073   |    0.277    |   770.6    |       3303    |
| WLTP    | M5       | Cdc0.18_base |    18.93 |     73.8  |     0.2498 |    2.267 |     648.6 |     652.1 |       0 |            5 |        0.03056 |    0.5951   |    13.56   |        206.6  |
| WLTP    | M5       | Csc73.3      |    21.12 |     79.45 |     0.5142 |    3.842 |     646.8 |     653.7 |       0 |          140 |        0.05593 |    0.6045   |     2.704  |        185.4  |

## Findings
1. **Fixed-weight M3 dominates M5(k=1) in the nominal runs on every cycle.** M3(k=2) is lower than M5(k=1) on all three of
   Ib_rms, Ib_peak and Vdc_rmse on UDDS (9.72/46.6/0.191 vs 10.45/52.4/0.223), HWFET (18.52/38.5/0.198 vs 18.96/40.0/0.234),
   WLTP (18.34/71.6/0.209 vs 18.93/73.8/0.250) and US06 (32.05/90.0/1.523 vs 33.19/90.8/1.609); M3(k=3) does too.
   M3(k=1.5) already dominates on UDDS and HWFET (on WLTP it misses by 0.01 A in Ib_peak; on US06 it is worse in Ib_rms).
2. **Front geometry (nominal).** Increasing k in M3 lowers *both* Ib_rms and Vdc_rmse (no trade-off within the tested range),
   whereas in M5 a larger k lowers Ib_rms but raises Vdc_rmse. At equal Ib_rms the M5(k) curve lies to the right of
   (above in Vdc error than) the M3(k) curve on all four cycles; M5 reaches lower Ib_rms only at k=3, where M3(k=3) is at a
   comparable Ib_rms with clearly lower Vdc_rmse. M5 also shows more unserved-power samples (N_puns_1kW: e.g. US06 445–1003 vs 125–135; WLTP 5–57 vs 0).
3. **With measurement noise the ranking changes.** Under the noise model, M5(k=2) beats M3(k=2) on Ib_rms, Ib_peak, Vdc_rmse and total loss on
   both cycles in 20/20 seeds (UDDS: −1.21 A, −6.5 A, −0.078 V, −7.0 Wh; WLTP: −1.03 A, −6.3 A, −0.075 V, −5.8 Wh; all CIs exclude 0).
   M5(k=1) vs M3(k=2) is mixed: M5 has lower Vdc_rmse in 20/20 seeds (≈ −0.024 V) but higher Ib_rms (+0.74 A UDDS, +0.52 A WLTP, 0/20),
   higher Ib_peak (+2.1 A / +1.6 A, CIs exclude 0) and higher loss (+6.9 / +9.9 Wh). Noise raises Vdc_rmse ~6× (≈1.4 V vs ≈0.2 V) and losses
   by ≈12–35 %, so the noisy and nominal comparisons describe different operating regimes; the noise result depends on the specific noise model.
4. **Losses.** Total loss is dominated by the two converter branches (battery ohmic loss is only 2–10 Wh). Nominally M3(k=2) has lower total
   loss than M5(k=1) on all cycles (UDDS 103.4 vs 108.7 Wh, HWFET 98.7 vs 99.5, WLTP 199.7 vs 206.6, US06 158.5 vs 166.1), and M5 has higher
   SC throughput at every k. Differences are a few percent.
5. **Sensitivity.** Reducing Cdc to 0.018 F or 0.0018 F makes both controllers numerically unstable in this implementation: V_dc hits the
   520/780 V clip limits throughout (Nclip 24 k–43 k samples, Vdc_rmse 34–114 V, Ib_rms > 130 A, total losses ×11–21). These runs are not meaningful
   for comparing M3 and M5; they indicate the 0.1 s controller sampling cannot regulate a DC link that small (the instability is likely a
   sampling/discretisation artefact rather than a property of either cost function). With Csc = 73.3 F (≈1 kWh usable, Vsc0 = 350 V)
   both remain stable (Nclip = 0, min SOC_sc ≈ 0.60): Ib_rms rises ≈ 25–28 % (UDDS) / 10–12 % (WLTP), Vdc_rmse roughly doubles (≈ 0.50–0.52 V),
   N_puns_1kW rises to 106–140, total loss falls ≈ 8–10 %; M5 and M3 stay within ≈ 1–2 % of each other on Ib_rms/Vdc_rmse.
