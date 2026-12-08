function P = hess_params()
%HESS_PARAMS  Parameters of the EV battery-SC HESS (Table 2, Table 3, Sec. 3.1 of the manuscript).
%   All powers in kW, energies in J (SC, DC link) or kWh (battery), voltages in V.

% ---- Vehicle (Table 2) ---------------------------------------------------
P.m = 1800; P.g = 9.81; P.Crr = 0.012; P.rho = 1.225; P.Cd = 0.29; P.Af = 2.25;
P.eta_drv = 0.94; P.eta_reg = 0.85;
P.Pmot_max = 200; P.Preg_max = 120;
P.acc_ma_win = 5;          % 5-sample (0.5 s) centred moving average of acceleration (reproduces Table 4)

% ---- Battery ---------------------------------------------------------------
P.Eb_nom = 75; P.Vb_nom = 650; P.SOCb0 = 0.80; P.SOCb_min = 0.20; P.SOCb_max = 0.95;
P.Rb = 0.060; P.Ib_max = 320; P.Pb_dis = 180; P.Pb_ch = 100; P.tau_b = 0.12; P.eta_b = 0.97;
P.Qb = 1000*P.Eb_nom/P.Vb_nom;              % 115.38 Ah

% ---- Supercapacitor -------------------------------------------------------
P.Csc = 220; P.Vsc_min = 250; P.Vsc_max = 400; P.Vsc0 = 350;
P.SOCsc_min = 0.08; P.SOCsc_max = 0.95;
P.Psc_dis = 150; P.Psc_ch = 90; P.tau_sc = 0.04; P.eta_sc = 0.97;

% ---- DC link -------------------------------------------------------------------
P.Vdc_ref = 650; P.Cdc = 0.18;

% ---- EMS (Sec. 3.1, Table 3) ---------------------------------------------
P.dt = 0.1; P.dt_sub = 0.05; P.Np = 10; P.nc = 61; P.nf = 31; P.KVdc = 0.65;
P.wI0 = 1.0; P.wdI0 = 0.55; P.wV0 = 2.8; P.wSC0 = 0.95;
P.wE = 1.0; P.epsE = 0.010; P.wT = 8; P.lamT = 0.03; P.rho_pen = 4e4; P.epsT = 0.005; P.wdu = 0.18;

% ---- derived (controller uses nominal capacitance) -------------------------
P.Esc_min = 0.5*P.Csc*P.Vsc_min^2;
P.Esc_max = 0.5*P.Csc*P.Vsc_max^2;
P = hess_set_vsc0(P, P.Vsc0);
end
