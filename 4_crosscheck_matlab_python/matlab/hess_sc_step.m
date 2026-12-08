function [Esc_next, Vsc_next, SOCsc_next, nclip] = hess_sc_step(Psc, Esc, Csc_scale, P) %#codegen
%HESS_SC_STEP  Energy-domain supercapacitor, one plant sub-step (Eq. 7).
%   Plant capacitance may differ from the controller's nominal value (Csc_scale).
Cpl  = P.Csc*Csc_scale;
Emin = 0.5*Cpl*P.Vsc_min^2;  Emax = 0.5*Cpl*P.Vsc_max^2;
if Psc >= 0
    Pscc = Psc/P.eta_sc;
else
    Pscc = Psc*P.eta_sc;
end
nclip = 0;
Esc_next = Esc - 1000*Pscc*P.dt_sub;
if Esc_next < Emin || Esc_next > Emax
    Esc_next = min(max(Esc_next, Emin), Emax); nclip = 1;
end
Vsc_next   = sqrt(2*Esc_next/Cpl);
SOCsc_next = (Esc_next - Emin)/(Emax - Emin);
end
