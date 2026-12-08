function [K, L] = run_hess_loop(csvfile, opt)
%RUN_HESS_LOOP  Pure-MATLAB discrete simulation with exactly the same block functions and
%   signal timing as the Simulink model HESS_ASGPC.slx (no Simulink needed).
%   Use it as the third leg of the cross-check: Python reference <-> this loop <-> Simulink.
%
%   opt fields (all optional):
%     method   3 | 5 | 6        (M3, M5, M6)             default 5
%     Vsc0     initial SC voltage                         default 350
%     Rb_scale, Csc_scale  plant-only mismatch            default 1
%     scale, reserve, margin, keepBest  (see hess_ems_step)
%     kf       1 = Kalman filter on the SC energy in the EMS (see hess_ems_block)
%     noise    N x 4 matrix of standard normals [SOCb Vsc Vdc Pdem] (or [] for none)
%     grade    handle theta = f(t, Tend)                  default none
%
%   Example:  K = run_hess_loop('../cycles/UDDS.csv', struct('method',5))
if nargin < 2, opt = struct(); end
d = struct('method',5,'Vsc0',350,'Rb_scale',1,'Csc_scale',1,'scale',1,'reserve',1, ...
           'margin',0.002,'keepBest',0,'kf',0,'noise',[],'grade',[]);
fn = fieldnames(d);
for i = 1:numel(fn)
    if ~isfield(opt, fn{i}), opt.(fn{i}) = d.(fn{i}); end
end
P = hess_set_vsc0(hess_params(), opt.Vsc0);
cfg = [opt.method; opt.scale; opt.reserve; opt.margin; opt.keepBest; opt.kf];
[t, Pdem] = hess_drive_cycle(csvfile, P, opt.grade);
N = numel(t);
sig = [0.002 1.0 0.7 1.0];
if isempty(opt.noise), nz = zeros(N,4); else, nz = opt.noise(1:N,:).*sig; end

clear hess_ems_block                       % reset persistent state
ab  = 1 - exp(-P.dt_sub/P.tau_b);  asc = 1 - exp(-P.dt_sub/P.tau_sc);
% unit-delay states (initial conditions = Simulink ICs)
SOCb = P.SOCb0; Esc = 0.5*P.Csc*opt.Csc_scale*P.Vsc0^2; Edc = 0.5*P.Cdc*P.Vdc_ref^2;
Vsc = P.Vsc0; Vdc = P.Vdc_ref; Ib = 0; Vb = P.Vb_nom*(0.91 + 0.1125*P.SOCb0);
Pb = 0; Psc = 0; SOCsc = P.SOCsc0;
L.Ib = zeros(N,1); L.Vdc = L.Ib; L.SOCsc = L.Ib; L.Vsc = L.Ib; L.Puns = L.Ib; L.fallback = L.Ib;
L.SOCb = L.Ib; L.Pb = L.Ib; L.Psc = L.Ib; L.Pb_cmd = L.Ib; L.Psc_cmd = L.Ib; L.wI = L.Ib; L.wSC = L.Ib;
nclip = 0; Vpre_max = 0;
for k = 1:N
    for s = 1:2                                    % two plant sub-steps of 0.05 s
        [Pb_cmd, Psc_cmd, dg] = hess_ems_block(Pdem(k) + nz(k,4), SOCb + nz(k,1), Vsc + nz(k,2), ...
                                Vdc + nz(k,3), Ib, Vb, Pb, Psc, cfg, P);
        Pb  = Pb  + ab *(Pb_cmd  - Pb);            % converter first-order response
        Psc = Psc + asc*(Psc_cmd - Psc);
        [Ib, Vb, SOCb, c1]       = hess_battery_step(Pb, SOCb, opt.Rb_scale, P);
        [Esc, Vsc, SOCsc, c2]    = hess_sc_step(Psc, Esc, opt.Csc_scale, P);
        [Edc, Vdc, Vpre, c3]     = hess_dclink_step(Pb, Psc, Pdem(k), Edc, P);
        nclip = nclip + c1 + c2 + c3;
        Vpre_max = max(Vpre_max, abs(Vpre - P.Vdc_ref));
    end
    L.Ib(k) = Ib; L.Vdc(k) = Vdc; L.SOCsc(k) = SOCsc; L.Vsc(k) = Vsc; L.SOCb(k) = SOCb;
    L.Puns(k) = Pdem(k) - Pb - Psc; L.fallback(k) = dg(2); L.Pb(k) = Pb; L.Psc(k) = Psc;
    L.Pb_cmd(k) = Pb_cmd; L.Psc_cmd(k) = Psc_cmd; L.wI(k) = dg(3); L.wSC(k) = dg(6);
end
L.t = t; L.Pdem = Pdem; L.nclip = nclip; L.Vpre_max = Vpre_max;
K = hess_kpi(L, P, opt.Csc_scale);
end
