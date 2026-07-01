%% =========================================================
%% STATION 4 — Feedforward Control Test Suite
%% =========================================================
% Runs six feedforward scenarios without changing the original Station 4
% simulation. The suite compares perfect, biased, absent, ramped, and noisy
% flow estimates while retaining PID + Smith Predictor residual feedback.
%% =========================================================

clear; clc; close all;
init_cooling_params;

params = struct( ...
    'Ts', Ts, 'K_d', K_d, 'tau_d', tau_d, 'theta', theta, ...
    'N_delay', N_delay, 'tau_motor', tau_motor, ...
    'v_pull_min', v_pull_min, 'v_pull_max', v_pull_max, ...
    'v_pull_nom', v_pull_nom, ...
    'K_model', K_model, 'tau_model', tau_model, ...
    'theta_model', theta_model, 'N_model', N_model, ...
    'Kp_pid', Kp_pid, 'Ki_pid', Ki_pid, 'Kd_pid', Kd_pid, ...
    'tau_f', tau_f, 'rho_poly', rho_poly, 'Cp_poly', Cp_poly, ...
    'd_target', d_target, 'T_die', T_die, ...
    'm_water', m_water, 'Cp_water', Cp_water, ...
    'h_bath', h_bath, 'A_bath', A_bath, ...
    'Q_filament', Q_filament, 'Q_cooling', Q_cooling, ...
    'T_ambient', T_ambient);

%% Test definitions
scenarios = struct( ...
    'id', {'FF1', 'FF2', 'FF3', 'FF4', 'FF5', 'FF6'}, ...
    'name', { ...
        'Perfect 5% estimate', ...
        'Underestimate: 4% for actual 5%', ...
        'Overestimate: 6% for actual 5%', ...
        'Unmeasured 5% disturbance', ...
        'Measured 5% flow ramp', ...
        'Noisy measured 5% step'}, ...
    'kind', {'step', 'step', 'step', 'step', 'ramp', 'noisy'}, ...
    'actual_final', {0.05, 0.05, 0.05, 0.05, 0.05, 0.05}, ...
    'estimated_final', {0.05, 0.04, 0.06, 0.00, 0.05, 0.05}, ...
    'ramp_time', {0, 0, 0, 0, 5.0, 0}, ...
    'flow_noise_sigma', {0, 0, 0, 0, 0, 0.005}, ...
    'estimate_filter_tau', {0, 0, 0, 0, 0, 0.25});

n_tests = numel(scenarios);
all_data = cell(n_tests, 1);
empty_result = struct( ...
    'id', '', 'name', '', 'peak_error', NaN, ...
    'settling_time', NaN, 'out_of_spec_pct', NaN, ...
    'final_mean', NaN, 'final_std', NaN, ...
    'max_abs_feedforward', NaN, 'verdict', '');
results = repmat(empty_result, n_tests, 1);

fprintf('\n=== Station 4 Feedforward Test Suite ===\n');
fprintf('Actual transport delay: %.2f s\n', theta);
fprintf('Nominal puller speed: %.4f m/min\n\n', v_pull_nom);

for test_idx = 1:n_tests
    scenario = scenarios(test_idx);
    [test_data, test_result] = run_feedforward_case( ...
        scenario, time, params, d_target, T_bath_SP, hyst_bath, ...
        T_bath_init, sigma_d, sigma_bath, dist_time, d_warn);

    all_data{test_idx} = test_data;
    results(test_idx) = test_result;

    fprintf('%s — %s\n', scenario.id, scenario.name);
    fprintf('  Peak |error|: %.4f mm\n', test_result.peak_error);
    if isnan(test_result.settling_time)
        fprintf('  Settle to +/-0.02 mm for 2 s: NOT achieved\n');
    else
        fprintf('  Settle to +/-0.02 mm for 2 s: %.2f s after arrival\n', ...
            test_result.settling_time);
    end
    fprintf('  Out of specification: %.2f%% of evaluation window\n', ...
        test_result.out_of_spec_pct);
    fprintf('  Final mean/std: %.4f / %.4f mm\n', ...
        test_result.final_mean, test_result.final_std);
    fprintf('  Maximum |feedforward correction|: %.4f m/min\n', ...
        test_result.max_abs_feedforward);
    fprintf('  Verdict: %s\n\n', test_result.verdict);
end

%% Summary table
summary_table = table( ...
    string({results.id})', string({results.name})', ...
    [results.peak_error]', [results.settling_time]', ...
    [results.out_of_spec_pct]', [results.final_mean]', ...
    [results.final_std]', [results.max_abs_feedforward]', ...
    string({results.verdict})', ...
    'VariableNames', {'Test', 'Scenario', 'PeakError_mm', ...
    'SettlingTime_s', 'OutOfSpec_pct', 'FinalMean_mm', ...
    'FinalStd_mm', 'MaxFeedforward_m_min', 'Verdict'});

disp(summary_table);

%% Output paths
script_dir = fileparts(mfilename('fullpath'));
figures_dir = fullfile(script_dir, '..', 'Figures');
if ~exist(figures_dir, 'dir')
    mkdir(figures_dir);
end

%% Figure 1: measured diameter for all six cases
fig1 = figure('Name', 'Feedforward Tests — Diameter', ...
    'Position', [80 60 1200 850]);

for test_idx = 1:n_tests
    subplot(3, 2, test_idx);
    d = all_data{test_idx};
    plot(time, d.d_measured, 'b', 'LineWidth', 0.8); hold on;
    yline(d_target, 'k--', 'Setpoint');
    yline(d_target + d_warn, 'r--');
    yline(d_target - d_warn, 'r--');
    xline(dist_time, 'm:', 'Flow event');
    xline(dist_time + theta, 'Color', [0.2 0.6 0.2], ...
        'LineStyle', ':', 'Label', 'Sensor arrival');
    title(sprintf('%s — %s', scenarios(test_idx).id, ...
        scenarios(test_idx).name));
    xlabel('Time (s)'); ylabel('Diameter (mm)');
    xlim([10 70]); ylim([1.68 1.82]); grid on;
end
sgtitle('Station 4 — Feedforward + PID/Smith Diameter Tests');
exportgraphics(fig1, fullfile(figures_dir, ...
    'Fig_Feedforward_Diameter_Tests.png'), 'Resolution', 300);

%% Figure 2: peak-error and out-of-specification comparison
fig2 = figure('Name', 'Feedforward Tests — Summary', ...
    'Position', [120 100 950 650]);

subplot(2, 1, 1);
bar([results.peak_error] * 1000); hold on;
yline(d_warn * 1000, 'r--', '50 micrometre tolerance', ...
    'LineWidth', 1.2);
set(gca, 'XTick', 1:n_tests, 'XTickLabel', {scenarios.id});
ylabel('Peak absolute error (micrometres)');
title('Transient Peak Diameter Error'); grid on;

subplot(2, 1, 2);
bar([results.out_of_spec_pct]);
set(gca, 'XTick', 1:n_tests, 'XTickLabel', {scenarios.id});
ylabel('Out-of-specification samples (%)');
xlabel('Feedforward test');
title('Specification Violations in 40 s Evaluation Window'); grid on;

sgtitle('Station 4 — Feedforward Test Summary');
exportgraphics(fig2, fullfile(figures_dir, ...
    'Fig_Feedforward_Test_Summary.png'), 'Resolution', 300);

save(fullfile(figures_dir, 'feedforward_test_results.mat'), ...
    'results', 'scenarios', 'all_data', 'summary_table');
writetable(summary_table, fullfile(figures_dir, ...
    'feedforward_test_results.csv'));

fprintf('Saved feedforward figures and results to:\n  %s\n', figures_dir);

%% =========================================================
%% Local test functions
%% =========================================================
function [data, result] = run_feedforward_case(scenario, time, params, ...
    d_target, T_bath_SP, hyst_bath, T_bath_init, sigma_d, ...
    sigma_bath, dist_time, d_warn)

Ts = params.Ts;
N_steps = numel(time);

% Identical diameter/bath noise across tests; separate reproducible flow noise.
rng(42);
noise_d = sigma_d * randn(N_steps, 1);
noise_bath = sigma_bath * randn(N_steps, 1);
rng(1000 + sum(double(scenario.id)));
noise_flow = scenario.flow_noise_sigma * randn(N_steps, 1);

data.d_measured = zeros(N_steps, 1);
data.d_actual = zeros(N_steps, 1);
data.v_pull_cmd = zeros(N_steps, 1);
data.v_pull_act = zeros(N_steps, 1);
data.flow_actual = zeros(N_steps, 1);
data.flow_estimated = zeros(N_steps, 1);
data.delta_v_ff = zeros(N_steps, 1);
data.delta_v_fb = zeros(N_steps, 1);
data.d_hat = zeros(N_steps, 1);
data.T_bath = zeros(N_steps, 1);

plant_delay_buffer = zeros(params.N_delay, 1);
plant_delay_ptr = 1;

ctrl_state = struct( ...
    'd_model', 0, ...
    'delay_buffer', zeros(params.N_model, 1), ...
    'buf_ptr', 1, 'I', 0, 'D_filt', 0, ...
    'd_hat_prev', 0, 'v_pull_prev', params.v_pull_nom, ...
    'e_prev', 0);

d_plant = 0;
v_motor = params.v_pull_nom;
T_bath_cur = T_bath_init;
cooling_fan = 0;
flow_est_filt = 0;

for k = 1:N_steps
    t = time(k);
    [flow_actual, flow_est_raw] = flow_signals( ...
        scenario, t, dist_time, noise_flow(k));

    if scenario.estimate_filter_tau > 0
        alpha_flow = Ts / (scenario.estimate_filter_tau + Ts);
        flow_est_filt = flow_est_filt + ...
            alpha_flow * (flow_est_raw - flow_est_filt);
    else
        flow_est_filt = flow_est_raw;
    end

    [d_plant, v_motor, T_bath_cur, ~] = ...
        sim_diameter_plant_feedforward(ctrl_state.v_pull_prev, ...
        d_plant, v_motor, T_bath_cur, cooling_fan, ...
        flow_actual, params);

    d_delayed = plant_delay_buffer(plant_delay_ptr);
    plant_delay_buffer(plant_delay_ptr) = d_plant;
    plant_delay_ptr = mod(plant_delay_ptr, params.N_delay) + 1;
    d_measured = d_target + d_delayed + noise_d(k);

    T_bath_meas = T_bath_cur + noise_bath(k);
    if T_bath_meas > T_bath_SP + hyst_bath
        cooling_fan = 1;
    elseif T_bath_meas < T_bath_SP - hyst_bath
        cooling_fan = 0;
    end

    [v_cmd, ctrl_state, terms] = ...
        smith_predictor_pid_feedforward(d_measured, d_target, ...
        flow_est_filt, ctrl_state, params);

    data.d_measured(k) = d_measured;
    data.d_actual(k) = d_plant;
    data.v_pull_cmd(k) = v_cmd;
    data.v_pull_act(k) = v_motor;
    data.flow_actual(k) = flow_actual;
    data.flow_estimated(k) = flow_est_filt;
    data.delta_v_ff(k) = terms.delta_v_ff;
    data.delta_v_fb(k) = terms.delta_v_fb;
    data.d_hat(k) = terms.d_hat;
    data.T_bath(k) = T_bath_cur;
end

arrival_time = dist_time + params.theta;
idx_start = find(time >= arrival_time, 1, 'first');
idx_end = find(time >= arrival_time + 40, 1, 'first');
if isempty(idx_end), idx_end = N_steps; end

eval_error = abs(data.d_measured(idx_start:idx_end) - d_target);
[peak_error, peak_idx] = max(eval_error);

hold_samples = round(2 / Ts);
settling_time = NaN;
for q = peak_idx:(numel(eval_error) - hold_samples)
    if all(eval_error(q:q + hold_samples) <= 0.02)
        settling_time = (q - 1) * Ts;
        break;
    end
end

final_idx = time >= time(end) - 10;
out_of_spec_pct = 100 * mean(eval_error > d_warn);

peak_pass = peak_error <= d_warn;
settle_pass = ~isnan(settling_time) && settling_time <= 15;
if peak_pass && settle_pass
    verdict = 'PASS';
elseif peak_pass || settle_pass
    verdict = 'PARTIAL';
else
    verdict = 'FAIL';
end

result = struct( ...
    'id', scenario.id, 'name', scenario.name, ...
    'peak_error', peak_error, 'settling_time', settling_time, ...
    'out_of_spec_pct', out_of_spec_pct, ...
    'final_mean', mean(data.d_measured(final_idx)), ...
    'final_std', std(data.d_measured(final_idx)), ...
    'max_abs_feedforward', max(abs(data.delta_v_ff)), ...
    'verdict', verdict);
end

function [flow_actual, flow_est] = flow_signals( ...
    scenario, t, dist_time, flow_noise)

if t < dist_time
    flow_actual = 0;
else
    switch scenario.kind
        case 'ramp'
            ramp_fraction = min((t - dist_time) / scenario.ramp_time, 1);
            flow_actual = scenario.actual_final * ramp_fraction;
        otherwise
            flow_actual = scenario.actual_final;
    end
end

switch scenario.kind
    case 'ramp'
        if t < dist_time
            flow_est = 0;
        else
            ramp_fraction = min((t - dist_time) / scenario.ramp_time, 1);
            flow_est = scenario.estimated_final * ramp_fraction;
        end
    case 'noisy'
        flow_est = flow_actual + flow_noise;
    otherwise
        if t < dist_time
            flow_est = 0;
        else
            flow_est = scenario.estimated_final;
        end
end

% Protect the square-root relationship from an invalid flow ratio.
flow_actual = max(flow_actual, -0.95);
flow_est = max(flow_est, -0.95);
end
