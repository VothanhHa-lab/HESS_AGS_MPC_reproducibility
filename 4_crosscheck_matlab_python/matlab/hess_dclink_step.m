function [Edc_next, Vdc_next, Vpre, nclip] = hess_dclink_step(Pb, Psc, Pdem, Edc, P) %#codegen
%HESS_DCLINK_STEP  Energy-form DC-link update, one plant sub-step (Eq. 8), with plant clipping
%   at 0.8*Vref and 1.2*Vref (Sec. 5.2).
Edc_next = Edc + 1000*P.dt_sub*(Pb + Psc - Pdem);
Vpre = sqrt(max(2*Edc_next/P.Cdc, 0));
Vdc_next = min(max(Vpre, 0.8*P.Vdc_ref), 1.2*P.Vdc_ref);
nclip = 0;
if Vdc_next ~= Vpre
    nclip = 1;
    Edc_next = 0.5*P.Cdc*Vdc_next^2;
end
end
