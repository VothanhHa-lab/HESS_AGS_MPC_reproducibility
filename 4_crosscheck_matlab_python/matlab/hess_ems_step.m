function [Pb_cmd, Psc_cmd, dg] = hess_ems_step(u, P, cfg) %#codegen
%HESS_EMS_STEP  One call of the activation-grade-scheduled predictive EMS (Algorithm 1).
%   Notation follows the revised manuscript: sat_[a,b](x) = min{b, max{a, x}} (functions
%   sat01 and clip below), weights w_I, w_dI, w_V, w_SC (Eq. 10), cost Eq. (12) with
%   dI_hat_j = I_hat_j - I_hat_(j-1), I_hat_0 = I_b(k).
%   u   = [Pdem; Pdem_prev; SOCb; Vsc; Vdc; Ib; Vb; Pb; Psc; Pb_prev]   (measured values)
%   cfg = [method; scale; reserve; margin; keepBest]
%         method 3 = M3 fixed weights, 5 = M5 scheduled, 6 = M6 (M5 + SC-SOC candidate screen)
%         scale  : multiplier scaling f_q -> 1 + s(f_q-1) (Table 10), nominal 1
%         reserve: 1 = mild SC reserve term on, 0 = off (ablation)
%         margin : M6 screening margin (0.002 -> interval [0.082, 0.948])
%         keepBest: 1 = append best coarse candidate to the fine grid
%   dg   = [J; fallback; wI; wdI; wV; wSC; mu_s; SOCref]

Pdem = u(1); Pdem_prev = u(2); SOCb = u(3); Vsc = u(4); Vdc = u(5);
Ib_m = u(6); Vb_m = u(7); Pb_m = u(8); Psc_m = u(9); Pb_prev = u(10);
method = cfg(1); scale = cfg(2); reserve = cfg(3); margin = cfg(4); keepBest = cfg(5);

dt = P.dt; Np = P.Np;
Emin = P.Esc_min; Emax = P.Esc_max;                    % nominal capacitance
Esc  = 0.5*P.Csc*Vsc^2;
SOCsc = (Esc - Emin)/(Emax - Emin);
SOCsc0 = P.SOCsc0;
dP = (Pdem - Pdem_prev)/dt;                             % kW/s

% ---- 3.1.2 activation grades ---------------------------------------------------
mu_tr = sat01(max(Pdem,0)/(0.75*P.Pmot_max));
mu_br = sat01(max(-Pdem,0)/(0.85*P.Preg_max));
mu_dP = sat01(abs(dP)/70);
mu_V  = sat01(abs(Vdc - P.Vdc_ref)/12);
mu_bl = sat01((0.48 - SOCb)/0.23);
eSC   = SOCsc - SOCsc0;
mu_s  = sat01(0.32*mu_tr + 0.50*mu_dP + 0.10*mu_bl + 0.08*mu_V);       % Eq. (9)
mu_drift = sat01(abs(eSC)/0.030);

% ---- 3.1.3 weight scheduling ----------------------------------------------------
if method == 3
    fI = 1; fdI = 1; fV = 1; fSC = 1;
else
    fI  = clip(1 + 4.50*mu_s + 0.70*mu_dP, 0.80, 5.00);
    fdI = clip(1 + 1.10*mu_s + 0.38*mu_dP, 0.80, 2.80);
    fV  = clip(1 + 0.82*mu_V + 0.28*mu_dP + 0.08*mu_br, 0.98, 2.10);
    fSC = clip(1 - mu_s + 0.15*mu_drift, 0.25, 1.15);
    fI = 1 + scale*(fI-1); fdI = 1 + scale*(fdI-1); fV = 1 + scale*(fV-1); fSC = 1 + scale*(fSC-1);
end
wI = P.wI0*fI; wdI = P.wdI0*fdI; wV = P.wV0*fV; wSC = P.wSC0*fSC;      % Eq. (10)

% ---- 3.1.4 SC reserve and state-dependent limits ---------------------------------
if dP < -20
    rdP = -0.003*sat01((-dP - 20)/60);
else
    rdP = 0;
end
if reserve > 0.5
    rSC = 0.007*mu_tr + 0.004*mu_dP - 0.010*mu_br + rdP;
else
    rSC = 0;
end
SOCref = clip(SOCsc0 + rSC, SOCsc0 - 0.012, SOCsc0 + 0.012);
Pb_dis  = P.Pb_dis *clip((SOCb  - P.SOCb_min )/0.30, 0.55, 1);
Psc_dis = P.Psc_dis*clip((SOCsc - P.SOCsc_min)/0.20, 0.40, 1);
umin = -P.Pb_ch; umax = Pb_dis;

% ---- 3.1.7 coarse-to-fine search -----------------------------------------------
nc = 61; nf = 31;            % fixed grid sizes (Table 3); literal constants keep sizes fixed for code generation
h  = (umax - umin)/(nc - 1);
Gc = linspace(umin, umax, nc).';
C = struct('Pdem',Pdem,'dP',dP,'Pb_m',Pb_m,'Psc_m',Psc_m,'Vdc',Vdc,'SOCb',SOCb,'Esc',Esc, ...
           'SOCsc',SOCsc,'Ib_m',Ib_m,'Vb_m',Vb_m,'Pb_prev',Pb_prev,'Pb_dis',Pb_dis,'Psc_dis',Psc_dis, ...
           'wI',wI,'wdI',wdI,'wV',wV,'wSC',wSC,'SOCref',SOCref,'margin',margin);
[Jc, okc] = eval_cand(Gc, C, P);
[ic, fb1] = pick(Jc, okc, method);
uc = Gc(ic);
a = max(uc - 1.5*h, umin); b = min(uc + 1.5*h, umax);
Gf = zeros(nf+1,1);
Gf(1:nf) = linspace(a, b, nf).';
if keepBest > 0.5
    Gf(nf+1) = uc;
else
    Gf(nf+1) = Gf(1);          % duplicate (no effect on argmin), keeps a fixed size for codegen
end
[Jf, okf] = eval_cand(Gf, C, P);
[jf, fb2] = pick(Jf, okf, method);
Pb_cmd = Gf(jf);

Ptot = Pdem + P.KVdc*(P.Vdc_ref - Vdc);
Psc_cmd = clip(Ptot - Pb_cmd, -P.Psc_ch, Psc_dis);
dg = [Jf(jf); double(fb1 || fb2); wI; wdI; wV; wSC; mu_s; SOCref];

end

% ================================================================================
function [J, ok] = eval_cand(uu, C, P)
    % 10-step prediction of each candidate (Sec. 3.1.5) and cost Eq. (12)-(13)
dt = P.dt; Np = P.Np; Emin = P.Esc_min; Emax = P.Esc_max; SOCsc0 = P.SOCsc0;
Pdem = C.Pdem; dP = C.dP; Pb_dis = C.Pb_dis; Psc_dis = C.Psc_dis; Vdc = C.Vdc;
wI = C.wI; wdI = C.wdI; wV = C.wV; wSC = C.wSC; SOCref = C.SOCref;
    n   = numel(uu);
    ub  = min(max(uu, -P.Pb_ch), Pb_dis);
    Pbh = C.Pb_m*ones(n,1); Psch = C.Psc_m*ones(n,1);
    Vh  = Vdc*ones(n,1);  sb = C.SOCb*ones(n,1); E = C.Esc*ones(n,1);
    Iprev = C.Ib_m*ones(n,1);
    Jrun = zeros(n,1); Phi = zeros(n,1); ok = true(n,1);
    ab  = 1 - exp(-dt/P.tau_b); asc = 1 - exp(-dt/P.tau_sc);
    lo  = P.SOCsc_min + C.margin; hi = P.SOCsc_max - C.margin;
    ssc = C.SOCsc*ones(n,1);
    for j = 1:Np
        Pd   = min(max(Pdem + j*dt*dP, -P.Preg_max), P.Pmot_max);       % Eq. (11)
        Ptj  = Pd + P.KVdc*(P.Vdc_ref - Vh);
        Pscc_cmd = min(max(Ptj - ub, -P.Psc_ch), Psc_dis);
        Pbh  = Pbh  + ab *(ub       - Pbh);
        Psch = Psch + asc*(Pscc_cmd - Psch);
        Pbc  = Pbh;  Pbc(Pbh >= 0)  = Pbh(Pbh >= 0)/P.eta_b;  Pbc(Pbh < 0)  = Pbh(Pbh < 0)*P.eta_b;
        Pscc = Psch; Pscc(Psch >= 0) = Psch(Psch >= 0)/P.eta_sc; Pscc(Psch < 0) = Psch(Psch < 0)*P.eta_sc;
        Ibh  = 1000*Pbc/C.Vb_m;
        sb   = sb - Pbc*dt/3600/P.Eb_nom;
        E    = E - 1000*Pscc*dt;
        ssc  = (E - Emin)/(Emax - Emin);
        Vh   = Vh + 1000*dt*(Pbh + Psch - Pd)./(P.Cdc*max(Vh, 300));
        eE   = max(abs(ssc - SOCsc0) - P.epsE, 0);
        Jrun = Jrun + wI*(Ibh/P.Ib_max).^2 + wdI*((Ibh - Iprev)/P.Ib_max).^2 ...
             + wV*((Vh - P.Vdc_ref)/25).^2 + wSC*(ssc - SOCref).^2 + P.wE*eE.^2;
        Phi  = Phi + max(P.SOCb_min - sb, 0).^2 + max(sb - P.SOCb_max, 0).^2 ...
             + max(P.SOCsc_min - ssc, 0).^2 + max(ssc - P.SOCsc_max, 0).^2 ...
             + (max(abs(Ibh) - P.Ib_max, 0)/P.Ib_max).^2;
        ok   = ok & (ssc >= lo) & (ssc <= hi);                          % Eq. (16)
        Iprev = Ibh;
    end
    eT = max(abs(ssc - SOCsc0) - P.epsT, 0);
    J  = Jrun/Np + (P.wT + P.lamT*P.rho_pen)*eT.^2 ...
       + 1.35*P.wdu*((uu - C.Pb_prev)/Pb_dis).^2 + P.rho_pen*Phi;
end


function [i, fb] = pick(J, ok, method)
% Eq. (17): screened argmin with fallback (M6); plain argmin otherwise
fb = false;
if method == 6
    if any(ok)
        Jm = J; Jm(~ok) = inf;
    else
        Jm = J; fb = true;
    end
else
    Jm = J;
end
[~, i] = min(Jm);
end

function y = sat01(x)
% sat_[0,1](x)
y = min(1, max(0, x));
end

function y = clip(x, lo, hi)
% sat_[lo,hi](x)
y = min(max(x, lo), hi);
end
