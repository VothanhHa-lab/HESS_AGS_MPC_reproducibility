"""Reference (re-implemented) simulator for
'Activation-Grade-Scheduled Predictive Control for Battery-Supercapacitor EV Energy Management'.
Re-built from the equations in the manuscript (Revision 1) to cross-check the Simulink model.
Controllers: M3 (fixed weights), M5 (activation-grade scheduled), M6 (M5 + SC-SOC candidate screen).
"""
import numpy as np, sys, json, time

P = dict(
    # vehicle
    m=1800.0, g=9.81, Crr=0.012, rho=1.225, Cd=0.29, Af=2.25, eta_drv=0.94, eta_reg=0.85,
    Pmot_max=200.0, Preg_max=120.0, acc_ma_win=5,
    # battery
    Eb_nom=75.0, Vb_nom=650.0, SOCb0=0.80, SOCb_min=0.20, SOCb_max=0.95, Rb=0.060, Ib_max=320.0,
    Pb_dis=180.0, Pb_ch=100.0, tau_b=0.12, eta_b=0.97,
    # supercapacitor
    Csc=220.0, Vsc_min=250.0, Vsc_max=400.0, Vsc0=350.0, SOCsc_min=0.08, SOCsc_max=0.95,
    Psc_dis=150.0, Psc_ch=90.0, tau_sc=0.04, eta_sc=0.97,
    # DC link
    Vdc_ref=650.0, Cdc=0.18,
    # EMS
    dt=0.1, dt_sub=0.05, Np=10, nc=61, nf=31, KVdc=0.65,
    wI0=1.0, wdI0=0.55, wV0=2.8, wSC0=0.95, wE=1.0, epsE=0.010,
    wT=8.0, lamT=0.03, rho_pen=4e4, epsT=0.005, wdu=0.18,
    keep_best_coarse=False,
    pred_vdc_corr='pred',   # 'pred': KVdc*(Vref-Vhat_j) ; 'meas': KVdc*(Vref-Vdc(k)) ; 'none'
    plant_dem='hold',       # 'hold': Pdem(k) over sub-steps ; 'interp': linear between k and k+1
)


def S(x):
    return np.minimum(1.0, np.maximum(0.0, x))


def drive_cycle(csv, p=P, grade=None):
    """Return t (0.1 s grid) and DC-side demand Pdem (kW).
    Acceleration = central difference of interpolated speed + 5-sample (0.5 s) moving average.
    This reproduces Table 4 (max/min demand, p99 and max |dPdem|)."""
    d = np.loadtxt(csv, delimiter=',', skiprows=1)
    t = np.arange(0.0, d[-1, 0] + 1e-9, p['dt'])
    v = np.interp(t, d[:, 0], d[:, 1]) / 3.6
    a = np.gradient(v, p['dt'])
    w = p['acc_ma_win']
    a = np.convolve(a, np.ones(w) / w, 'same')
    th = np.zeros_like(t) if grade is None else grade(t)
    F = p['m'] * a + p['m'] * p['g'] * p['Crr'] * np.cos(th) + p['m'] * p['g'] * np.sin(th) \
        + 0.5 * p['rho'] * p['Cd'] * p['Af'] * v ** 2
    Pw = F * v / 1000.0
    Pd = np.where(Pw >= 0, Pw / p['eta_drv'], p['eta_reg'] * Pw)
    return t, np.clip(Pd, -p['Preg_max'], p['Pmot_max'])


def sc_energy_bounds(p):
    return 0.5 * p['Csc'] * p['Vsc_min'] ** 2, 0.5 * p['Csc'] * p['Vsc_max'] ** 2


def controller(meas, mem, p, method, scale=1.0, reserve=True, margin=0.002):
    """One EMS call. meas: dict(Pdem,SOCb,Vsc,Vdc,Ib,Vb,Pb,Psc). mem: dict(Pdem_prev,Pb_prev).
    Returns Pb_cmd, Psc_cmd, info."""
    dt, Np = p['dt'], p['Np']
    Emin, Emax = sc_energy_bounds(p)                      # nominal capacitance (controller)
    Esc = 0.5 * p['Csc'] * meas['Vsc'] ** 2
    SOCsc = (Esc - Emin) / (Emax - Emin)
    SOCsc0 = (0.5 * p['Csc'] * p['Vsc0'] ** 2 - Emin) / (Emax - Emin)
    Pdem = meas['Pdem']
    dP = (Pdem - mem['Pdem_prev']) / dt                     # kW/s
    Vdc, SOCb = meas['Vdc'], meas['SOCb']

    # ---- activation grades -----------------------------------------------------
    mu_tr = S(max(Pdem, 0) / (0.75 * p['Pmot_max']))
    mu_br = S(max(-Pdem, 0) / (0.85 * p['Preg_max']))
    mu_dP = S(abs(dP) / 70.0)
    mu_V = S(abs(Vdc - p['Vdc_ref']) / 12.0)
    mu_bl = S((0.48 - SOCb) / 0.23)
    eSC = SOCsc - SOCsc0
    mu_s = S(0.32 * mu_tr + 0.50 * mu_dP + 0.10 * mu_bl + 0.08 * mu_V)
    mu_drift = S(abs(eSC) / 0.030)
    if method == 'M3':
        fI = fdI = fV = fSC = 1.0
    else:
        fI = np.clip(1 + 4.50 * mu_s + 0.70 * mu_dP, 0.80, 5.00)
        fdI = np.clip(1 + 1.10 * mu_s + 0.38 * mu_dP, 0.80, 2.80)
        fV = np.clip(1 + 0.82 * mu_V + 0.28 * mu_dP + 0.08 * mu_br, 0.98, 2.10)
        fSC = np.clip(1 - mu_s + 0.15 * mu_drift, 0.25, 1.15)
        fI, fdI, fV, fSC = [1 + scale * (f - 1) for f in (fI, fdI, fV, fSC)]
    wI, wdI, wV, wSC = p['wI0'] * fI, p['wdI0'] * fdI, p['wV0'] * fV, p['wSC0'] * fSC

    # ---- SC reserve reference ------------------------------------------------------
    rdP = -0.003 * S((-dP - 20) / 60) if dP < -20 else 0.0
    rSC = 0.007 * mu_tr + 0.004 * mu_dP - 0.010 * mu_br + rdP if reserve else 0.0
    SOCref = np.clip(SOCsc0 + rSC, SOCsc0 - 0.012, SOCsc0 + 0.012)

    # ---- state-dependent limits ----------------------------------------------------
    Pb_dis = p['Pb_dis'] * np.clip((SOCb - p['SOCb_min']) / 0.30, 0.55, 1.0)
    Psc_dis = p['Psc_dis'] * np.clip((SOCsc - p['SOCsc_min']) / 0.20, 0.40, 1.0)
    umin, umax = -p['Pb_ch'], Pb_dis

    ab = 1 - np.exp(-dt / p['tau_b'])
    asc = 1 - np.exp(-dt / p['tau_sc'])
    Ib_max, Vref = p['Ib_max'], p['Vdc_ref']
    lo, hi = p['SOCsc_min'] + margin, p['SOCsc_max'] - margin

    def evaluate(u):
        u = np.asarray(u, float)
        n = u.size
        Pb = np.full(n, meas['Pb']); Psc = np.full(n, meas['Psc'])
        Vh = np.full(n, Vdc); sb = np.full(n, SOCb); E = np.full(n, Esc)
        Iprev = np.full(n, meas['Ib'])
        Jrun = np.zeros(n); Phi = np.zeros(n); ok = np.ones(n, bool)
        ub = np.clip(u, -p['Pb_ch'], Pb_dis)
        for j in range(1, Np + 1):
            Pd = np.clip(Pdem + j * dt * dP, -p['Preg_max'], p['Pmot_max'])
            if p['pred_vdc_corr'] == 'pred':
                Ptot = Pd + p['KVdc'] * (Vref - Vh)
            elif p['pred_vdc_corr'] == 'meas':
                Ptot = Pd + p['KVdc'] * (Vref - Vdc)
            else:
                Ptot = Pd
            Psc_cmd = np.clip(Ptot - ub, -p['Psc_ch'], Psc_dis)
            Pb += ab * (ub - Pb)
            Psc += asc * (Psc_cmd - Psc)
            Pbc = np.where(Pb >= 0, Pb / p['eta_b'], Pb * p['eta_b'])
            Pscc = np.where(Psc >= 0, Psc / p['eta_sc'], Psc * p['eta_sc'])
            Ib = 1000 * Pbc / meas['Vb']
            sb = sb - Pbc * dt / 3600.0 / p['Eb_nom']
            E = E - 1000 * Pscc * dt
            ssc = (E - Emin) / (Emax - Emin)
            Vh = Vh + 1000 * dt * (Pb + Psc - Pd) / (p['Cdc'] * np.maximum(Vh, 300.0))
            eE = np.maximum(np.abs(ssc - SOCsc0) - p['epsE'], 0)
            Jrun += (wI * (Ib / Ib_max) ** 2 + wdI * ((Ib - Iprev) / Ib_max) ** 2
                     + wV * ((Vh - Vref) / 25.0) ** 2 + wSC * (ssc - SOCref) ** 2 + p['wE'] * eE ** 2)
            Phi += (np.maximum(p['SOCb_min'] - sb, 0) ** 2 + np.maximum(sb - p['SOCb_max'], 0) ** 2
                    + np.maximum(p['SOCsc_min'] - ssc, 0) ** 2 + np.maximum(ssc - p['SOCsc_max'], 0) ** 2
                    + (np.maximum(np.abs(Ib) - Ib_max, 0) / Ib_max) ** 2)
            ok &= (ssc >= lo) & (ssc <= hi)
            Iprev = Ib
        eT = np.maximum(np.abs(ssc - SOCsc0) - p['epsT'], 0)
        J = Jrun / Np + (p['wT'] + p['lamT'] * p['rho_pen']) * eT ** 2 \
            + 1.35 * p['wdu'] * ((u - mem['Pb_prev']) / Pb_dis) ** 2 + p['rho_pen'] * Phi
        return J, ok

    def pick(G):
        J, ok = evaluate(G)
        fb = False
        if method == 'M6':
            if ok.any():
                Jm = np.where(ok, J, np.inf)
            else:
                Jm, fb = J, True
        else:
            Jm = J
        i = int(np.argmin(Jm))
        return G[i], J[i], fb

    h = (umax - umin) / (p['nc'] - 1)
    Gc = np.linspace(umin, umax, p['nc'])
    uc, Jc, fb1 = pick(Gc)
    a, b = max(uc - 1.5 * h, umin), min(uc + 1.5 * h, umax)
    Gf = np.linspace(a, b, p['nf'])
    if p['keep_best_coarse']:
        Gf = np.r_[Gf, uc]
    uf, Jf, fb2 = pick(Gf)

    Ptot = Pdem + p['KVdc'] * (Vref - Vdc)
    Psc_cmd = float(np.clip(Ptot - uf, -p['Psc_ch'], Psc_dis))
    mem['Pdem_prev'] = Pdem
    mem['Pb_prev'] = uf
    return float(uf), Psc_cmd, dict(J=float(Jf), fallback=int(fb1 or fb2), wI=wI, wdI=wdI, wV=wV, wSC=wSC,
                                     mu_s=mu_s, SOCref=SOCref)


def simulate(csv, method='M5', p=P, Vsc0=None, Rb_scale=1.0, Csc_scale=1.0, noise_seed=None,
             scale=1.0, reserve=True, margin=0.002, grade=None, verbose=False,
             kf=False, kf_sigP=2.0):
    p = dict(p)
    if Vsc0 is not None:
        p['Vsc0'] = Vsc0
    t, Pdem = drive_cycle(csv, p, grade)
    N = len(t)
    # plant parameters (mismatch only in plant)
    Rb = p['Rb'] * Rb_scale
    Csc_pl = p['Csc'] * Csc_scale
    Emin_pl, Emax_pl = 0.5 * Csc_pl * p['Vsc_min'] ** 2, 0.5 * Csc_pl * p['Vsc_max'] ** 2
    Qb = 1000 * p['Eb_nom'] / p['Vb_nom']
    # plant states
    SOCb, Vsc, Vdc = p['SOCb0'], p['Vsc0'], p['Vdc_ref']
    Esc = 0.5 * Csc_pl * Vsc ** 2
    Edc = 0.5 * p['Cdc'] * Vdc ** 2
    Pb = Psc = 0.0
    Ib, Vb = 0.0, p['Vb_nom'] * (0.91 + 0.1125 * SOCb)
    mem = dict(Pdem_prev=Pdem[0], Pb_prev=0.0)
    rng = np.random.default_rng(noise_seed) if noise_seed is not None else None
    nsub = int(round(p['dt'] / p['dt_sub']))
    hs = p['dt'] / nsub
    ab = 1 - np.exp(-hs / p['tau_b']); asc = 1 - np.exp(-hs / p['tau_sc'])
    log = {k: np.zeros(N) for k in ['Ib', 'Vdc', 'SOCb', 'SOCsc', 'Pb', 'Psc', 'Pb_cmd', 'Psc_cmd', 'Puns',
                                     'Vsc', 'Tsolve', 'fallback', 'wI', 'wdI', 'wV', 'wSC']}
    nclip = 0; dVpre = 0.0
    for k in range(N):
        meas = dict(Pdem=Pdem[k], SOCb=SOCb, Vsc=Vsc, Vdc=Vdc, Ib=Ib, Vb=Vb, Pb=Pb, Psc=Psc)
        if rng is not None:
            n4 = rng.standard_normal(4)
            meas['SOCb'] += 0.002 * n4[0]; meas['Vsc'] += 1.0 * n4[1]
            meas['Vdc'] += 0.7 * n4[2]; meas['Pdem'] += 1.0 * n4[3]
        if kf:
            # scalar Kalman filter on the SC energy (controller-side, nominal capacitance)
            # predict: E^- = E^+ - 1000*P_sc,cell*dt  (P_sc = measured SC branch power of the last step)
            # update : y = 0.5*Csc*Vsc_meas^2, R = (Csc*Vsc*sigma_V)^2 (linearised)
            Pc = meas['Psc'] / p['eta_sc'] if meas['Psc'] >= 0 else meas['Psc'] * p['eta_sc']
            y = 0.5 * p['Csc'] * meas['Vsc'] ** 2
            Rk = (p['Csc'] * max(meas['Vsc'], 1.0) * 1.0) ** 2
            Qk = (1000.0 * kf_sigP * p['dt']) ** 2
            if k == 0:
                kf_x, kf_P = y, Rk
            else:
                kf_x = kf_x - 1000.0 * Pc * p['dt']; kf_P = kf_P + Qk
                Kg = kf_P / (kf_P + Rk); kf_x = kf_x + Kg * (y - kf_x); kf_P = (1 - Kg) * kf_P
            meas['Vsc'] = np.sqrt(2 * max(kf_x, 1.0) / p['Csc'])
        t0 = time.perf_counter()
        Pb_cmd, Psc_cmd, info = controller(meas, mem, p, method, scale, reserve, margin)
        log['Tsolve'][k] = (time.perf_counter() - t0) * 1e3
        for isub in range(nsub):
            if p['plant_dem'] == 'interp' and k + 1 < N:
                Pd_k = Pdem[k] + (isub + 1) / nsub * (Pdem[k + 1] - Pdem[k])
            else:
                Pd_k = Pdem[k]
            Pb += ab * (Pb_cmd - Pb)
            Psc += asc * (Psc_cmd - Psc)
            # battery (Eq. 4-6)
            Voc = p['Vb_nom'] * (0.91 + 0.1125 * SOCb)
            Pbc = Pb / p['eta_b'] if Pb >= 0 else Pb * p['eta_b']
            disc = Voc ** 2 - 4 * Rb * 1000 * Pbc
            if disc < 0:
                disc = 0.0; nclip += 1
            Ib = (Voc - np.sqrt(disc)) / (2 * Rb)
            if abs(Ib) > p['Ib_max']:
                Ib = np.sign(Ib) * p['Ib_max']; nclip += 1
            Vb = Voc - Rb * Ib
            SOCb -= Ib * hs / (3600 * Qb)
            if not (p['SOCb_min'] - 0.2 <= SOCb <= 1.0):
                SOCb = min(max(SOCb, 0.0), 1.0); nclip += 1
            # supercapacitor (energy domain)
            Pscc = Psc / p['eta_sc'] if Psc >= 0 else Psc * p['eta_sc']
            Enew = Esc - 1000 * Pscc * hs
            if Enew < Emin_pl or Enew > Emax_pl:
                Enew = min(max(Enew, Emin_pl), Emax_pl); nclip += 1
            Esc = Enew
            Vsc = np.sqrt(2 * Esc / Csc_pl)
            # DC link (Eq. 8)
            Edc += 1000 * hs * (Pb + Psc - Pd_k)
            Vpre = np.sqrt(max(2 * Edc / p['Cdc'], 0.0))
            dVpre = max(dVpre, abs(Vpre - p['Vdc_ref']))
            Vdc = min(max(Vpre, 0.8 * p['Vdc_ref']), 1.2 * p['Vdc_ref'])
            if Vdc != Vpre:
                nclip += 1; Edc = 0.5 * p['Cdc'] * Vdc ** 2
        SOCsc_pl = (Esc - Emin_pl) / (Emax_pl - Emin_pl)
        for kk, vv in [('Ib', Ib), ('Vdc', Vdc), ('SOCb', SOCb), ('SOCsc', SOCsc_pl), ('Pb', Pb), ('Psc', Psc),
                       ('Pb_cmd', Pb_cmd), ('Psc_cmd', Psc_cmd), ('Puns', Pdem[k] - Pb - Psc), ('Vsc', Vsc),
                       ('fallback', info['fallback']), ('wI', info['wI']), ('wdI', info['wdI']),
                       ('wV', info['wV']), ('wSC', info['wSC'])]:
            log[kk][k] = vv
    log['t'] = t; log['Pdem'] = Pdem
    Ibr = np.sqrt(np.mean(log['Ib'] ** 2)); Ipk = np.max(np.abs(log['Ib']))
    Idot = np.r_[0, np.diff(log['Ib'])] / p['dt']; IdR = np.sqrt(np.mean(Idot ** 2))
    kpi = dict(
        Ib_rms=Ibr, Ib_peak=Ipk, Jstress=0.40 * Ibr / 180 + 0.35 * Ipk / 320 + 0.25 * IdR / 250,
        Vdc_rmse=np.sqrt(np.mean((log['Vdc'] - p['Vdc_ref']) ** 2)), dV_pre=dVpre,
        Puns_int_kWh=np.sum(np.abs(log['Puns'])) * p['dt'] / 3600, Puns_max=np.max(np.abs(log['Puns'])),
        N_puns_1kW=int(np.sum(np.abs(log['Puns']) > 1.0)), Nclip=nclip,
        dEsc_Wh=Csc_pl / 7200 * (log['Vsc'][-1] ** 2 - p['Vsc0'] ** 2),
        N_sc_lt_008=int(np.sum(log['SOCsc'] < 0.08 - 1e-6)), min_SOCsc=float(np.min(log['SOCsc'])),
        N_fallback=int(np.sum(log['fallback'])), t_mean_ms=float(np.mean(log['Tsolve'])))
    return kpi, log


if __name__ == '__main__':
    cyc = sys.argv[1]; meth = sys.argv[2]
    kw = json.loads(sys.argv[3]) if len(sys.argv) > 3 else {}
    kpi, _ = simulate(cyc, meth, **kw)
    print(json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in kpi.items()}))
