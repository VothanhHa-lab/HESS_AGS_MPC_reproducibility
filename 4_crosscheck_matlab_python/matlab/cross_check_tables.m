function R = cross_check_tables(useSimulink, cases)
%CROSS_CHECK_TABLES  Re-run the manuscript scenarios and compare with
%   (i) the values printed in the paper and (ii) the independent Python reference.
%
%   R = cross_check_tables            % Simulink model HESS_ASGPC.slx
%   R = cross_check_tables(false)     % pure-MATLAB loop (same equations, no Simulink)
%   R = cross_check_tables(true, 1:4) % only the first 4 cases of reference_values.csv
%
%   Output: results_cross_check.csv and figures in ./figs
if nargin < 1, useSimulink = true; end
here = fileparts(mfilename('fullpath')); addpath(here);
root = fileparts(here);
T = readtable(fullfile(root, 'reference_values.csv'), 'TextType', 'string');
if nargin < 2, cases = 1:height(T); end
noiseFile = fullfile(root, 'noise', 'noise_seeds.mat');
if ~exist(fullfile(here, 'figs'), 'dir'), mkdir(fullfile(here, 'figs')); end

R = T(cases, :);
R.SL_Ib_rms = nan(numel(cases),1); R.SL_Ib_peak = R.SL_Ib_rms; R.SL_Vdc_rmse = R.SL_Ib_rms;
R.SL_dEsc_Wh = R.SL_Ib_rms; R.SL_N_sc008 = R.SL_Ib_rms; R.SL_min_SOCsc = R.SL_Ib_rms;
R.SL_Nclip = R.SL_Ib_rms; R.SL_Puns_kWh = R.SL_Ib_rms;
logs = cell(numel(cases),1);
for ii = 1:numel(cases)
    r = T(cases(ii), :);
    opt = struct('method', double(extractAfter(r.method, 'M')), 'Vsc0', r.Vsc0, ...
                 'Rb_scale', r.Rb_scale, 'Csc_scale', r.Csc_scale);
    if r.noise_seed > 0
        S = load(noiseFile, sprintf('seed_%d', r.noise_seed));
        opt.noise = S.(sprintf('seed_%d', r.noise_seed));
    end
    if r.grade10 > 0
        opt.grade = @(t, Tend) atan(0.10)*double(t >= 0.30*Tend & t <= 0.65*Tend);
    end
    csv = fullfile(root, 'cycles', r.cycle + ".csv");
    tic;
    if useSimulink
        [K, L] = run_hess_simulink(char(csv), opt);
    else
        [K, L] = run_hess_loop(char(csv), opt);
    end
    fprintf('%-6s %-3s %-11s  Ib_rms %8.3f (paper %8.3f | py %8.3f)  peak %8.3f (paper %8.3f)  Vdc %6.3f (paper %6.3f)  [%4.0f s]\n', ...
        r.cycle, r.method, r.scenario, K.Ib_rms, r.paper_Ib_rms, r.py_Ib_rms, K.Ib_peak, r.paper_Ib_peak, ...
        K.Vdc_rmse, r.paper_Vdc_rmse, toc);
    R.SL_Ib_rms(ii) = K.Ib_rms; R.SL_Ib_peak(ii) = K.Ib_peak; R.SL_Vdc_rmse(ii) = K.Vdc_rmse;
    R.SL_dEsc_Wh(ii) = K.dEsc_Wh; R.SL_N_sc008(ii) = K.N_sc008; R.SL_min_SOCsc(ii) = K.min_SOCsc;
    R.SL_Nclip(ii) = K.Nclip; R.SL_Puns_kWh(ii) = K.Puns_kWh;
    logs{ii} = L;
end
R.err_vs_paper_Ib_rms_pct = 100*(R.SL_Ib_rms - R.paper_Ib_rms)./R.paper_Ib_rms;
R.err_vs_py_Ib_rms_pct    = 100*(R.SL_Ib_rms - R.py_Ib_rms)./R.py_Ib_rms;
writetable(R, fullfile(here, 'results_cross_check.csv'));
save(fullfile(here, 'results_cross_check_logs.mat'), 'R', 'logs', '-v7.3');
plot_cross_check(R, logs, fullfile(here, 'figs'));
end

function plot_cross_check(R, logs, figdir)
% Fig. 5-type bar comparison and Fig. 8-type SC SOC trajectories (when available)
nom = R.scenario == "nominal350";
if any(nom)
    Rn = R(nom, :); cyc = unique(Rn.cycle, 'stable');
    f = figure('Color', 'w', 'Position', [100 100 1100 330]);
    q = {'Ib_rms', 'Ib_peak', 'Vdc_rmse'}; ttl = {'I_{b,RMS} (A)', 'max|I_b| (A)', 'RMSE V_{dc} (V)'};
    for s = 1:3
        subplot(1, 3, s); hold on; Y = nan(numel(cyc), 4);
        for c = 1:numel(cyc)
            for m = ["M3" "M5"]
                rr = Rn(Rn.cycle == cyc(c) & Rn.method == m, :);
                if isempty(rr), continue; end
                k = 1 + 2*(m == "M5");
                Y(c, k) = rr.(['SL_' q{s}]); Y(c, k+1) = rr.(['paper_' q{s}]);
            end
        end
        bar(Y); set(gca, 'XTick', 1:numel(cyc), 'XTickLabel', cyc); title(ttl{s}); grid on;
        if s == 1, legend('M3 Simulink', 'M3 paper', 'M5 Simulink', 'M5 paper', 'Location', 'northwest'); end
    end
    saveas(f, fullfile(figdir, 'fig5_check_M3_M5.png'));
end
nb = find(R.scenario == "nominal267");
if ~isempty(nb)
    f = figure('Color', 'w', 'Position', [100 100 1100 400]); cyc = unique(R.cycle(nb), 'stable');
    for c = 1:numel(cyc)
        subplot(1, numel(cyc), c); hold on;
        for i = nb(R.cycle(nb) == cyc(c)).'
            plot(logs{i}.t, logs{i}.SOCsc, 'DisplayName', char(R.method(i)));
        end
        yline(0.08, '--k', 'DisplayName', '0.08'); title(cyc(c) + " - V_{sc}(0) = 267 V");
        xlabel('t (s)'); ylabel('SOC_{sc}'); legend; grid on; ylim([0.075 0.12]);
    end
    saveas(f, fullfile(figdir, 'fig8_check_SOCsc_M5_M6.png'));
end
end
