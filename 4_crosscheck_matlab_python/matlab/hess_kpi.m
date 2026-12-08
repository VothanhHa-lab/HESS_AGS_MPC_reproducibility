function K = hess_kpi(L, P, Csc_scale)
%HESS_KPI  Performance measures of Sec. 4.1.4 and 5.2 from logs sampled once per EMS step.
%   L fields (column vectors, one sample per EMS call, value at the end of the step):
%   Ib, Vdc, Vpre_max, SOCsc, Vsc, Puns, fallback, nclip
if nargin < 3, Csc_scale = 1; end
dt = P.dt;
K.Ib_rms   = sqrt(mean(L.Ib.^2));                                  % Eq. (18)
K.Ib_peak  = max(abs(L.Ib));
Idot       = [0; diff(L.Ib)]/dt;
K.Idot_rms = sqrt(mean(Idot.^2));
K.Jstress  = 0.40*K.Ib_rms/180 + 0.35*K.Ib_peak/320 + 0.25*K.Idot_rms/250;   % Eq. (19)
K.Vdc_rmse = sqrt(mean((L.Vdc - P.Vdc_ref).^2));                   % Eq. (20)
K.dV_pre   = L.Vpre_max;
K.dV_max   = max(abs(L.Vdc - P.Vdc_ref));
K.Puns_kWh = sum(abs(L.Puns))*dt/3600;
K.Puns_max = max(abs(L.Puns));
K.N_puns1  = sum(abs(L.Puns) > 1);
K.Nclip    = L.nclip;
K.dEsc_Wh  = P.Csc*Csc_scale/7200*(L.Vsc(end)^2 - P.Vsc0^2);        % Eq. (26)
K.N_sc008  = sum(L.SOCsc < 0.08 - 1e-6);                            % Eq. (25)
K.min_SOCsc = min(L.SOCsc);
K.N_fb     = sum(L.fallback);
end
