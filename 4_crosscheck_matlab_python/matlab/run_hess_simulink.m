function [K, L] = run_hess_simulink(csvfile, opt, mdl)
%RUN_HESS_SIMULINK  Run HESS_ASGPC.slx for one driving cycle / controller / scenario.
%   opt: same fields as run_hess_loop (method, Vsc0, Rb_scale, Csc_scale, scale, reserve,
%        margin, keepBest, kf, noise, grade).
%   Returns the KPIs (hess_kpi) and the logs sampled once per EMS step (end of step),
%   which correspond sample-by-sample to run_hess_loop and to the Python reference.
%
%   Example:
%     K = run_hess_simulink('../cycles/WLTP.csv', struct('method',5));
%     K = run_hess_simulink('../cycles/WLTP.csv', struct('method',6,'Vsc0',267));
if nargin < 2, opt = struct(); end
if nargin < 3, mdl = 'HESS_ASGPC'; end
here = fileparts(mfilename('fullpath')); addpath(here);
d = struct('method',5,'Vsc0',350,'Rb_scale',1,'Csc_scale',1,'scale',1,'reserve',1, ...
           'margin',0.002,'keepBest',0,'kf',0,'noise',[],'grade',[]);
fn = fieldnames(d);
for i = 1:numel(fn)
    if ~isfield(opt, fn{i}), opt.(fn{i}) = d.(fn{i}); end
end
P = hess_set_vsc0(hess_params(), opt.Vsc0);
[t, Pdem] = hess_drive_cycle(csvfile, P, opt.grade);
N = numel(t);
sig = [0.002 1.0 0.7 1.0];
if isempty(opt.noise), nz = zeros(N,4); else, nz = opt.noise(1:N,:).*sig; end

% ---- workspace variables used by the model
assignin('base', 'P', P);
assignin('base', 'cfg', [opt.method; opt.scale; opt.reserve; opt.margin; opt.keepBest; opt.kf]);
assignin('base', 'Rb_scale', opt.Rb_scale);
assignin('base', 'Csc_scale', opt.Csc_scale);
assignin('base', 'Esc0', 0.5*P.Csc*opt.Csc_scale*P.Vsc0^2);
% Data time stamps are moved 1 us earlier so that the zero-order hold of From Workspace
% always picks sample k at t = 0.1k even with floating-point rounding of n*0.05.
tt = t; tt(2:end) = tt(2:end) - 1e-6;
assignin('base', 'Pdem_ts', [tt Pdem]);
assignin('base', 'noise_ts', [tt nz]);
assignin('base', 'Tstop', P.dt*(N-1) + P.dt_sub);       % 2N base steps

if ~exist(fullfile(here, [mdl '.slx']), 'file'), build_hess_simulink(mdl); end
load_system(fullfile(here, [mdl '.slx']));
out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
A = out.get('simlog');
A = A(2:2:2*N, :);                    % value at the end of each 0.1-s EMS step

L.t = t; L.Pdem = Pdem;
L.Ib = A(:,1); L.Vdc = A(:,2); L.SOCsc = A(:,3); L.Vsc = A(:,4); L.Puns = A(:,5);
L.SOCb = A(:,6); L.Pb = A(:,7); L.Psc = A(:,8); L.Pb_cmd = A(:,9); L.Psc_cmd = A(:,10);
L.Vb = A(:,14); L.J = A(:,15); L.fallback = A(:,16); L.wI = A(:,17); L.wdI = A(:,18);
L.wV = A(:,19); L.wSC = A(:,20); L.mu_s = A(:,21); L.SOCref = A(:,22);
Afull = out.get('simlog');
L.Vpre_max = max(abs(Afull(:,12) - P.Vdc_ref));
L.nclip = sum(Afull(:,13));
K = hess_kpi(L, P, opt.Csc_scale);
end
