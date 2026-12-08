function [t, Pdem, v] = hess_drive_cycle(csvfile, P, gradeFcn)
%HESS_DRIVE_CYCLE  DC-side traction demand (Eqs. 2-3) on the 0.1-s EMS grid.
%   csvfile : 'time_s,speed_kmh' (1-s samples)
%   gradeFcn: optional handle theta = gradeFcn(t, Tend) in rad (e.g. sustained 10 % grade)
%   Acceleration = central difference of the interpolated speed, then a centred
%   5-sample moving average (zero padded at the ends). This choice reproduces the
%   demand statistics of Table 4 (max/min demand, p99 and max |dPdem|).
d  = csvread(csvfile, 1, 0);                    % works in MATLAB and Octave
t  = (0:P.dt:d(end,1)+1e-9)';
v  = interp1(d(:,1), d(:,2), t, 'linear')/3.6;
a  = gradient(v, P.dt);
w  = P.acc_ma_win;
a  = conv(a, ones(w,1)/w, 'same');
if nargin < 3 || isempty(gradeFcn)
    th = zeros(size(t));
else
    th = gradeFcn(t, t(end));
end
F  = P.m*a + P.m*P.g*P.Crr*cos(th) + P.m*P.g*sin(th) + 0.5*P.rho*P.Cd*P.Af*v.^2;
Pw = F.*v/1000;
Pdem = Pw/P.eta_drv;
Pdem(Pw < 0) = P.eta_reg*Pw(Pw < 0);
Pdem = min(max(Pdem, -P.Preg_max), P.Pmot_max);
end
