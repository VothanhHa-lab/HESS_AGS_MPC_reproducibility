function [Pb_cmd, Psc_cmd, dg] = hess_ems_block(Pdem_m, SOCb_m, Vsc_m, Vdc_m, Ib_m, Vb_m, Pb_m, Psc_m, cfg, P) %#codegen
%HESS_EMS_BLOCK  Body of the 'EMS' MATLAB Function block.
%   The model runs at the plant sub-step (0.05 s); the EMS is solved on every second
%   call (Ts = 0.1 s) and its commands are held in between (zero-order hold).
%   Inputs are the *measured* values (plant states delayed by one sub-step + noise).
%   cfg = [method; scale; reserve; margin; keepBest; kf]
%   kf = 1 enables the scalar Kalman filter on the SC energy (Sec. 6.1 of the revised paper):
%       predict  E^- = E^+ - 1000*P_sc,cell*dt          (P_sc = measured SC branch power)
%       update   y = 0.5*Csc*Vsc_m^2,  R = (Csc*Vsc_m*sigma_V)^2,  Q = (1000*sigma_P*dt)^2
%       sigma_V = 1 V (voltage-sensor noise), sigma_P = 2 kW (power-model error)
persistent cnt Pb_prev Pdem_prev hb hsc hdg kx kP
if isempty(cnt)
    cnt = 0; Pb_prev = 0; Pdem_prev = 0;      % vehicle at rest at t = 0 (Pdem(0) = 0)
    hb = 0; hsc = 0; hdg = zeros(8,1); kx = 0; kP = 0;
end
if mod(cnt, 2) == 0
    Vsc_use = Vsc_m;
    if numel(cfg) >= 6 && cfg(6) > 0.5
        if Psc_m >= 0, Pc = Psc_m/P.eta_sc; else, Pc = Psc_m*P.eta_sc; end
        y  = 0.5*P.Csc*Vsc_m^2;
        Rk = (P.Csc*max(Vsc_m, 1)*1.0)^2;
        Qk = (1000*2.0*P.dt)^2;
        if cnt == 0
            kx = y; kP = Rk;
        else
            kx = kx - 1000*Pc*P.dt;  kP = kP + Qk;
            Kg = kP/(kP + Rk);  kx = kx + Kg*(y - kx);  kP = (1 - Kg)*kP;
        end
        Vsc_use = sqrt(2*max(kx, 1)/P.Csc);
    end
    u = [Pdem_m; Pdem_prev; SOCb_m; Vsc_use; Vdc_m; Ib_m; Vb_m; Pb_m; Psc_m; Pb_prev];
    [hb, hsc, hdg] = hess_ems_step(u, P, cfg(1:5));
    Pb_prev = hb; Pdem_prev = Pdem_m;
end
cnt = cnt + 1;
Pb_cmd = hb; Psc_cmd = hsc; dg = hdg;
end
