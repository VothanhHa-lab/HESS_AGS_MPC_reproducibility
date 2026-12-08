function [Ib, Vb, SOCb_next, nclip] = hess_battery_step(Pb, SOCb, Rb_scale, P) %#codegen
%HESS_BATTERY_STEP  Reduced-order battery, one plant sub-step (Eqs. 4-6).
%   Pb : DC-link-side battery power (kW, + discharge)   SOCb : state at start of sub-step
Rb  = P.Rb*Rb_scale;
hs  = P.dt_sub;
Voc = P.Vb_nom*(0.91 + 0.1125*SOCb);
if Pb >= 0
    Pbc = Pb/P.eta_b;
else
    Pbc = Pb*P.eta_b;
end
nclip = 0;
disc = Voc^2 - 4*Rb*1000*Pbc;
if disc < 0
    disc = 0; nclip = nclip + 1;
end
Ib = (Voc - sqrt(disc))/(2*Rb);                     % Eq. (5)
if abs(Ib) > P.Ib_max
    Ib = sign(Ib)*P.Ib_max; nclip = nclip + 1;
end
Vb = Voc - Rb*Ib;
SOCb_next = SOCb - Ib*hs/(3600*P.Qb);               % Eq. (6)
if SOCb_next < 0 || SOCb_next > 1
    SOCb_next = min(max(SOCb_next, 0), 1); nclip = nclip + 1;
end
end
