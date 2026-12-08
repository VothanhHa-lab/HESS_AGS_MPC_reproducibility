function P = hess_set_vsc0(P, Vsc0)
%HESS_SET_VSC0  Set initial SC voltage and the dependent reference SOCsc,0.
P.Vsc0 = Vsc0;
P.SOCsc0 = (0.5*P.Csc*Vsc0^2 - P.Esc_min)/(P.Esc_max - P.Esc_min);   % 0.6154 @350 V, 0.0901 @267 V
end
