function mdl = build_hess_simulink(mdl)
%BUILD_HESS_SIMULINK  Programmatically create the Simulink model of the battery-SC EV HESS
%   with the activation-grade-scheduled predictive EMS (M3 / M5 / M6).
%
%   Structure (fixed-step discrete, base step = plant sub-step 0.05 s):
%     Drive cycle  ->  Pdem (From Workspace, zero-order hold of the 0.1-s demand)
%     Sensors      ->  delayed plant states + Gaussian noise (From Workspace)
%     EMS          ->  MATLAB Function, solved every 2nd sub-step (Ts = 0.1 s), Algorithm 1
%     Converters   ->  first-order discrete power response (tau_b = 0.12 s, tau_sc = 0.04 s)
%     Battery / SC / DC link -> MATLAB Function blocks, Eqs. (4)-(8), with Unit-Delay states
%
%   Workspace variables used by the model (set by run_hess_simulink.m):
%     P, cfg, Rb_scale, Csc_scale, Esc0, Pdem_ts, noise_ts, Tstop
%
%   Usage:  addpath(fileparts(mfilename('fullpath'))); build_hess_simulink;   % -> HESS_ASGPC.slx

if nargin < 1, mdl = 'HESS_ASGPC'; end
here = fileparts(mfilename('fullpath'));
addpath(here);

% default workspace variables so that the model can be opened / updated stand-alone
if ~evalin('base', 'exist(''P'',''var'')')
    P = hess_params();                                   assignin('base', 'P', P);
    assignin('base', 'cfg', [5; 1; 1; 0.002; 0; 0]);
    assignin('base', 'Rb_scale', 1);  assignin('base', 'Csc_scale', 1);
    assignin('base', 'Esc0', 0.5*P.Csc*P.Vsc0^2);
    assignin('base', 'Pdem_ts', [0 0; 1 0]);
    assignin('base', 'noise_ts', [0 0 0 0 0; 1 0 0 0 0]);
    assignin('base', 'Tstop', 1);
end

if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(fullfile(here, [mdl '.slx']), 'file'), delete(fullfile(here, [mdl '.slx'])); end
new_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', 'P.dt_sub', 'StartTime', '0', 'StopTime', 'Tstop', ...
    'ReturnWorkspaceOutputs', 'on', 'SaveTime', 'on', 'SaveOutput', 'off', ...
    'SignalLogging', 'off', 'AlgebraicLoopMsg', 'error');
try, set_param(mdl, 'EnableMultiTasking', 'off'); catch, end

W = 110; H = 50;                                          % default block size
pos = @(x, y, w, h) [x y x+w y+h];

% ---------------------------------------------------------------- sources
add_block('simulink/Sources/From Workspace', [mdl '/Drive cycle Pdem'], ...
    'VariableName', 'Pdem_ts', 'SampleTime', 'P.dt_sub', 'Interpolate', 'off', ...
    'OutputAfterFinalValue', 'Holding final value', 'Position', pos(30, 60, W, 40));
add_block('simulink/Sources/From Workspace', [mdl '/Sensor noise'], ...
    'VariableName', 'noise_ts', 'SampleTime', 'P.dt_sub', 'Interpolate', 'off', ...
    'OutputAfterFinalValue', 'Holding final value', 'Position', pos(30, 160, W, 40));
add_block('simulink/Signal Routing/Demux', [mdl '/NoiseDemux'], 'Outputs', '4', ...
    'Position', pos(170, 140, 5, 80));
add_line(mdl, 'Sensor noise/1', 'NoiseDemux/1');
add_block('simulink/Sources/Constant', [mdl '/cfg'], 'Value', 'cfg', 'Position', pos(30, 560, 60, 30));
add_block('simulink/Sources/Constant', [mdl '/Rb_scale'], 'Value', 'Rb_scale', 'Position', pos(560, 560, 60, 30));
add_block('simulink/Sources/Constant', [mdl '/Csc_scale'], 'Value', 'Csc_scale', 'Position', pos(560, 610, 60, 30));

% ---------------------------------------------------------------- unit delays (plant states)
UD = { 'z_SOCb',  'P.SOCb0';
       'z_Esc',   'Esc0';
       'z_Edc',   '0.5*P.Cdc*P.Vdc_ref^2';
       'z_Ib',    '0';
       'z_Vb',    'P.Vb_nom*(0.91+0.1125*P.SOCb0)';
       'z_Vsc',   'P.Vsc0';
       'z_Vdc',   'P.Vdc_ref';
       'z_Pb',    '0';
       'z_Psc',   '0' };
for i = 1:size(UD, 1)
    add_block('simulink/Discrete/Unit Delay', [mdl '/' UD{i,1}], 'InitialCondition', UD{i,2}, ...
        'SampleTime', 'P.dt_sub', 'Position', pos(1150, 40 + 60*(i-1), 50, 36), ...
        'Orientation', 'left');
end

% ---------------------------------------------------------------- sensors (+ noise)
S = {'Pdem_m', 'Drive cycle Pdem/1', 4;
     'SOCb_m', 'z_SOCb/1', 1;
     'Vsc_m',  'z_Vsc/1', 2;
     'Vdc_m',  'z_Vdc/1', 3};
for i = 1:size(S, 1)
    add_block('simulink/Math Operations/Sum', [mdl '/' S{i,1}], 'Inputs', '++', ...
        'Position', pos(260, 60 + 70*(i-1), 30, 30));
    add_line(mdl, S{i,2}, [S{i,1} '/1'], 'autorouting', 'on');
    add_line(mdl, sprintf('NoiseDemux/%d', S{i,3}), [S{i,1} '/2'], 'autorouting', 'on');
end

% ---------------------------------------------------------------- EMS (MATLAB Function)
ems = [mdl '/EMS (M3-M5-M6)'];
add_block('simulink/User-Defined Functions/MATLAB Function', ems, 'Position', pos(360, 60, 170, 420));
code = [ ...
 'function [Pb_cmd, Psc_cmd, dg] = EMS(Pdem_m, SOCb_m, Vsc_m, Vdc_m, Ib_m, Vb_m, Pb_m, Psc_m, cfg, P)' newline ...
 '%#codegen' newline ...
 '% Activation-grade-scheduled predictive EMS (M3/M5/M6), solved every 2nd sub-step (Ts = 0.1 s).' newline ...
 '% cfg = [method(3|5|6); scale; reserve; margin; keepBest; kf].  dg = [J; fallback; wI; wdI; wV; wSC; mu_s; SOCref]' newline ...
 '[Pb_cmd, Psc_cmd, dg] = hess_ems_block(Pdem_m, SOCb_m, Vsc_m, Vdc_m, Ib_m, Vb_m, Pb_m, Psc_m, cfg, P);' newline ...
 'end' newline];
set_mlfb(ems, code, {'P'});
add_line(mdl, 'Pdem_m/1', 'EMS (M3-M5-M6)/1', 'autorouting', 'on');
add_line(mdl, 'SOCb_m/1', 'EMS (M3-M5-M6)/2', 'autorouting', 'on');
add_line(mdl, 'Vsc_m/1',  'EMS (M3-M5-M6)/3', 'autorouting', 'on');
add_line(mdl, 'Vdc_m/1',  'EMS (M3-M5-M6)/4', 'autorouting', 'on');
add_line(mdl, 'z_Ib/1',   'EMS (M3-M5-M6)/5', 'autorouting', 'on');
add_line(mdl, 'z_Vb/1',   'EMS (M3-M5-M6)/6', 'autorouting', 'on');
add_line(mdl, 'z_Pb/1',   'EMS (M3-M5-M6)/7', 'autorouting', 'on');
add_line(mdl, 'z_Psc/1',  'EMS (M3-M5-M6)/8', 'autorouting', 'on');
add_line(mdl, 'cfg/1',    'EMS (M3-M5-M6)/9', 'autorouting', 'on');

% ---------------------------------------------------------------- converters
add_block('simulink/Discrete/Discrete Transfer Fcn', [mdl '/Battery DC-DC (tau_b)'], ...
    'Numerator', '[1-exp(-P.dt_sub/P.tau_b) 0]', 'Denominator', '[1 -exp(-P.dt_sub/P.tau_b)]', ...
    'SampleTime', 'P.dt_sub', 'Position', pos(600, 80, 130, 50));
add_block('simulink/Discrete/Discrete Transfer Fcn', [mdl '/SC DC-DC (tau_sc)'], ...
    'Numerator', '[1-exp(-P.dt_sub/P.tau_sc) 0]', 'Denominator', '[1 -exp(-P.dt_sub/P.tau_sc)]', ...
    'SampleTime', 'P.dt_sub', 'Position', pos(600, 200, 130, 50));
add_line(mdl, 'EMS (M3-M5-M6)/1', 'Battery DC-DC (tau_b)/1', 'autorouting', 'on');
add_line(mdl, 'EMS (M3-M5-M6)/2', 'SC DC-DC (tau_sc)/1', 'autorouting', 'on');

% ---------------------------------------------------------------- battery
bat = [mdl '/Battery'];
add_block('simulink/User-Defined Functions/MATLAB Function', bat, 'Position', pos(820, 60, 150, 110));
set_mlfb(bat, [ ...
 'function [Ib, Vb, SOCb_next, nclip] = Battery(Pb, SOCb, Rb_scale, P)' newline '%#codegen' newline ...
 '% Eqs. (4)-(6): Rint battery, Coulomb counting' newline ...
 '[Ib, Vb, SOCb_next, nclip] = hess_battery_step(Pb, SOCb, Rb_scale, P);' newline 'end' newline], {'P'});
add_line(mdl, 'Battery DC-DC (tau_b)/1', 'Battery/1', 'autorouting', 'on');
add_line(mdl, 'z_SOCb/1', 'Battery/2', 'autorouting', 'on');
add_line(mdl, 'Rb_scale/1', 'Battery/3', 'autorouting', 'on');
add_line(mdl, 'Battery/1', 'z_Ib/1', 'autorouting', 'on');
add_line(mdl, 'Battery/2', 'z_Vb/1', 'autorouting', 'on');
add_line(mdl, 'Battery/3', 'z_SOCb/1', 'autorouting', 'on');

% ---------------------------------------------------------------- supercapacitor
sc = [mdl '/Supercapacitor'];
add_block('simulink/User-Defined Functions/MATLAB Function', sc, 'Position', pos(820, 220, 150, 110));
set_mlfb(sc, [ ...
 'function [Esc_next, Vsc_next, SOCsc, nclip] = Supercapacitor(Psc, Esc, Csc_scale, P)' newline '%#codegen' newline ...
 '% Eq. (7): energy-domain SC' newline ...
 '[Esc_next, Vsc_next, SOCsc, nclip] = hess_sc_step(Psc, Esc, Csc_scale, P);' newline 'end' newline], {'P'});
add_line(mdl, 'SC DC-DC (tau_sc)/1', 'Supercapacitor/1', 'autorouting', 'on');
add_line(mdl, 'z_Esc/1', 'Supercapacitor/2', 'autorouting', 'on');
add_line(mdl, 'Csc_scale/1', 'Supercapacitor/3', 'autorouting', 'on');
add_line(mdl, 'Supercapacitor/1', 'z_Esc/1', 'autorouting', 'on');
add_line(mdl, 'Supercapacitor/2', 'z_Vsc/1', 'autorouting', 'on');

% ---------------------------------------------------------------- DC link
dc = [mdl '/DC link'];
add_block('simulink/User-Defined Functions/MATLAB Function', dc, 'Position', pos(820, 380, 150, 110));
set_mlfb(dc, [ ...
 'function [Edc_next, Vdc, Vpre, nclip] = DClink(Pb, Psc, Pdem, Edc, P)' newline '%#codegen' newline ...
 '% Eq. (8): energy-form DC-link capacitor, plant clipping at 0.8/1.2 Vref' newline ...
 '[Edc_next, Vdc, Vpre, nclip] = hess_dclink_step(Pb, Psc, Pdem, Edc, P);' newline 'end' newline], {'P'});
add_line(mdl, 'Battery DC-DC (tau_b)/1', 'DC link/1', 'autorouting', 'on');
add_line(mdl, 'SC DC-DC (tau_sc)/1', 'DC link/2', 'autorouting', 'on');
add_line(mdl, 'Drive cycle Pdem/1', 'DC link/3', 'autorouting', 'on');
add_line(mdl, 'z_Edc/1', 'DC link/4', 'autorouting', 'on');
add_line(mdl, 'DC link/1', 'z_Edc/1', 'autorouting', 'on');
add_line(mdl, 'DC link/2', 'z_Vdc/1', 'autorouting', 'on');
add_line(mdl, 'Battery DC-DC (tau_b)/1', 'z_Pb/1', 'autorouting', 'on');
add_line(mdl, 'SC DC-DC (tau_sc)/1', 'z_Psc/1', 'autorouting', 'on');

% ---------------------------------------------------------------- unserved branch power, Eq. (24)
add_block('simulink/Math Operations/Sum', [mdl '/Puns'], 'Inputs', '+--', 'Position', pos(1050, 560, 30, 60));
add_line(mdl, 'Drive cycle Pdem/1', 'Puns/1', 'autorouting', 'on');
add_line(mdl, 'Battery DC-DC (tau_b)/1', 'Puns/2', 'autorouting', 'on');
add_line(mdl, 'SC DC-DC (tau_sc)/1', 'Puns/3', 'autorouting', 'on');

% ---------------------------------------------------------------- clip counter
add_block('simulink/Math Operations/Sum', [mdl '/nclip'], 'Inputs', '+++', 'Position', pos(1050, 660, 30, 60));
add_line(mdl, 'Battery/4', 'nclip/1', 'autorouting', 'on');
add_line(mdl, 'Supercapacitor/4', 'nclip/2', 'autorouting', 'on');
add_line(mdl, 'DC link/4', 'nclip/3', 'autorouting', 'on');

% ---------------------------------------------------------------- logging
% simlog columns: 1 Ib | 2 Vdc | 3 SOCsc | 4 Vsc | 5 Puns | 6 SOCb | 7 Pb | 8 Psc | 9 Pb_cmd | 10 Psc_cmd
%                 11 Pdem | 12 Vpre | 13 nclip | 14 Vb | 15-22 dg = [J fallback wI wdI wV wSC mu_s SOCref]
add_block('simulink/Signal Routing/Mux', [mdl '/LogMux'], 'Inputs', '15', 'Position', pos(1300, 300, 8, 400));
src = {'Battery/1', 'DC link/2', 'Supercapacitor/3', 'Supercapacitor/2', 'Puns/1', 'Battery/3', ...
       'Battery DC-DC (tau_b)/1', 'SC DC-DC (tau_sc)/1', 'EMS (M3-M5-M6)/1', 'EMS (M3-M5-M6)/2', ...
       'Drive cycle Pdem/1', 'DC link/3', 'nclip/1', 'Battery/2', 'EMS (M3-M5-M6)/3'};
for i = 1:numel(src)
    add_line(mdl, src{i}, sprintf('LogMux/%d', i), 'autorouting', 'on');
end
add_block('simulink/Sinks/To Workspace', [mdl '/simlog'], 'VariableName', 'simlog', ...
    'SaveFormat', 'Array', 'MaxDataPoints', 'inf', 'SampleTime', '-1', 'Position', pos(1360, 480, 90, 40));
add_line(mdl, 'LogMux/1', 'simlog/1');

% quick-look scopes
add_block('simulink/Sinks/Scope', [mdl '/Scope Ib'], 'Position', pos(1050, 760, 40, 40));
add_line(mdl, 'Battery/1', 'Scope Ib/1', 'autorouting', 'on');
add_block('simulink/Sinks/Scope', [mdl '/Scope Vdc'], 'Position', pos(1120, 760, 40, 40));
add_line(mdl, 'DC link/2', 'Scope Vdc/1', 'autorouting', 'on');

% annotation
note = sprintf(['Activation-grade-scheduled predictive EMS (M3/M5/M6) - battery-SC EV HESS\n' ...
    'Base step 0.05 s (plant sub-step); EMS solved every 0.1 s. cfg = [method; scale; reserve; margin; keepBest; kf]\n' ...
    'Run with run_hess_simulink.m (sets P, cfg, Pdem_ts, noise_ts, Esc0, Rb_scale, Csc_scale, Tstop).']);
try
    a = Simulink.Annotation([mdl '/HESS note']); a.Text = note; a.Position = [30 700 600 760];
catch
end

save_system(mdl, fullfile(here, [mdl '.slx']));
fprintf('Model %s.slx created in %s\n', mdl, here);
end

% ===================================================================================
function set_mlfb(blk, code, paramNames)
% Write the script of a MATLAB Function block and turn the listed arguments into
% Parameter-scope data (values taken from the workspace variable of the same name).
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = code;
for i = 1:numel(paramNames)
    d = ch.find('-isa', 'Stateflow.Data', 'Name', paramNames{i});
    if ~isempty(d)
        d.Scope = 'Parameter';
        try, d.Tunable = false; catch, end
    end
end
end
