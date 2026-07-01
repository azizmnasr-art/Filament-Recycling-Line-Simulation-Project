%% =========================================================
%% STATION 4 — Controller Architecture Comparison
%% =========================================================
% Compares four controller architectures under the same 5% melt-flow step:
%   C1 — Plain PID
%   C2 — Plain PID + feedforward
%   C3 — PID + Smith Predictor
%   C4 — Feedforward + PID + Smith Predictor
%
% Plain-PID cases use gains reduced to 40% of the Smith-loop gains because
% the full gains are not viable with the 10.74 s measurement delay.
%% =========================================================

clear; clc; close all;
init_cooling_params;

base_params = struct( ...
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

%% Comparison configuration
actual_flow_step = 0.05;
feedforward_estimate = 0.05;
plain_gain_factor = 0.40;

architectures = struct( ...
    'id', {'C1', 'C2', 'C3', 'C4'}, ...
    'name', { ...
        'Plain PID', ...
        'Plain PID + feedforward', ...
        'PID + Smith Predictor', ...
        'Feedforward + PID + Smith Predictor'}, ...
    'controller', {'plain', 'plain', 'smith', 'smith'}, ...
    'use_feedforward', {false, true, false, true});

n_cases = numel(architectures);
all_data = cell(n_cases, 1);
empty_result = struct( ...
    'id', '', 'name', '', 'controller', '', ...
    'feedforward', false, 'Kp', NaN, 'Ki', NaN, 'Kd', NaN, ...
    'peak_error', NaN, 'full_peak_error', NaN, ...
    'settling_time', NaN, 'out_of_spec_pct', NaN, ...
    'full_out_of_spec_pct', NaN, 'final_mean', NaN, ...
    'final_std', NaN, 'final_max_error', NaN, ...
    'max_abs_command', NaN, 'verdict', '');
results = repmat(empty_result, n_cases, 1);

fprintf('\n=== Station 4 Controller Architecture Comparison ===\n');
fprintf('Actual flow disturbance: %.1f%%\n', actual_flow_step * 100);
fprintf('Feedforward estimate when enabled: %.1f%%\n', ...
    feedforward_estimate * 100);
fprintf('Transport delay: %.2f s\n\n', theta);

for case_idx = 1:n_cases
    arch = architectures(case_idx);
    params = base_params;

    if strcmp(arch.controller, 'plain')
        params.Kp_pid = base_params.Kp_pid * plain_gain_factor;
        params.Ki_pid = base_params.Ki_pid * plain_gain_factor;
        params.Kd_pid = base_params.Kd_pid * plain_gain_factor;
    end

    [case_data, case_result] = run_architecture_case( ...
        arch, time, params, d_target, T_bath_SP, hyst_bath, ...
        T_bath_init, sigma_d, sigma_bath, dist_time, d_warn, ...
        actual_flow_step, feedforward_estimate);

    all_data{case_idx} = case_data;
    results(case_idx) = case_result;

    fprintf('%s — %s\n', arch.id, arch.name);
    fprintf('  Gains Kp/Ki/Kd: %.3f / %.3f / %.3f\n', ...
        case_result.Kp, case_result.Ki, case_result.Kd);
    fprintf('  Peak |error|: %.4f mm\n', case_result.peak_error);
    if isnan(case_result.settling_time)
        fprintf('  Settle to +/-0.02 mm for 2 s: NOT achieved\n');
    else
        fprintf('  Settle to +/-0.02 mm for 2 s: %.2f s after arrival\n', ...
            case_result.settling_time);
    end
    fprintf('  Out of specification: %.2f%%\n', ...
        case_result.out_of_spec_pct);
    fprintf('  Full post-arrival out of specification: %.2f%%\n', ...
        case_result.full_out_of_spec_pct);
    fprintf('  Final 10 s maximum |error|: %.4f mm\n', ...
        case_result.final_max_error);
    fprintf('  Verdict: %s\n\n', case_result.verdict);
end

%% Results table
summary_table = table( ...
    string({results.id})', string({results.name})', ...
    string({results.controller})', [results.feedforward]', ...
    [results.Kp]', [results.Ki]', [results.Kd]', ...
    [results.peak_error]', [results.full_peak_error]', ...
    [results.settling_time]', [results.out_of_spec_pct]', ...
    [results.full_out_of_spec_pct]', [results.final_mean]', ...
    [results.final_std]', [results.final_max_error]', ...
    [results.max_abs_command]', ...
    string({results.verdict})', ...
    'VariableNames', {'Test', 'Architecture', 'FeedbackType', ...
    'FeedforwardEnabled', 'Kp', 'Ki', 'Kd', 'PeakError_mm', ...
    'FullPeakError_mm', 'SettlingTime_s', 'OutOfSpec40s_pct', ...
    'FullOutOfSpec_pct', 'FinalMean_mm', 'FinalStd_mm', ...
    'FinalMaxError_mm', 'MaxCommand_m_min', 'Verdict'});
disp(summary_table);

script_dir = fileparts(mfilename('fullpath'));
figures_dir = fullfile(script_dir, '..', 'Figures');
if ~exist(figures_dir, 'dir'), mkdir(figures_dir); end

colors = lines(n_cases);
arrival_time = dist_time + theta;

%% Figure 1: individual diameter responses
fig1 = figure('Name', 'Architecture Comparison — Individual Responses', ...
    'Position', [70 60 1200 780]);
for case_idx = 1:n_cases
    subplot(2, 2, case_idx);
    d = all_data{case_idx};
    plot(time, d.d_measured, 'Color', colors(case_idx, :), ...
        'LineWidth', 0.8); hold on;
    yline(d_target, 'k--', 'Setpoint');
    yline(d_target + d_warn, 'r--');
    yline(d_target - d_warn, 'r--');
    xline(dist_time, 'm:', 'Flow event');
    xline(arrival_time, 'Color', [0.2 0.6 0.2], ...
        'LineStyle', ':', 'Label', 'Sensor arrival');
    title(sprintf('%s — %s', architectures(case_idx).id, ...
        architectures(case_idx).name));
    xlabel('Time (s)'); ylabel('Diameter (mm)');
    xlim([10 time(end)]); grid on;

    % Preserve tolerance-scale detail for successful cases while allowing
    % the unstable plain-PID response to remain visible in its own panel.
    local_window = d.d_measured(time >= 10);
    lower_limit = min(1.68, min(local_window) - 0.02);
    upper_limit = max(1.82, max(local_window) + 0.02);
    ylim([lower_limit upper_limit]);
end
sgtitle('Station 4 — Controller Architecture Diameter Responses');
exportgraphics(fig1, fullfile(figures_dir, ...
    'Fig_Controller_Architecture_Responses.png'), 'Resolution', 300);

%% Figure 2: overlay comparison using logarithmic error scale
fig2 = figure('Name', 'Architecture Comparison — Overlay', ...
    'Position', [90 60 1100 850]);

subplot(3, 1, 1);
for case_idx = 1:n_cases
    d = all_data{case_idx};
    plot(time, d.d_measured, 'Color', colors(case_idx, :), ...
        'LineWidth', 1.0); hold on;
end
yline(d_target, 'k--');
yline(d_target + d_warn, 'r--');
yline(d_target - d_warn, 'r--');
xline(arrival_time, 'k:');
ylabel('Diameter (mm)'); title('Measured Diameter');
xlim([10 time(end)]); grid on;
legend({architectures.name}, 'Location', 'best');

subplot(3, 1, 2);
for case_idx = 1:n_cases
    d = all_data{case_idx};
    error_um = max(abs(d.d_measured - d_target) * 1000, 0.1);
    semilogy(time, error_um, 'Color', colors(case_idx, :), ...
        'LineWidth', 1.0); hold on;
end
yline(d_warn * 1000, 'r--', '50 micrometre tolerance');
xline(arrival_time, 'k:');
ylabel('|Error| (micrometres)');
title('Absolute Diameter Error — Logarithmic Scale');
xlim([10 time(end)]); grid on;

subplot(3, 1, 3);
for case_idx = 1:n_cases
    d = all_data{case_idx};
    plot(time, d.v_pull_cmd, 'Color', colors(case_idx, :), ...
        'LineWidth', 0.9); hold on;
end
yline(v_pull_nom, 'k--', 'Nominal');
xline(dist_time, 'm:');
xlabel('Time (s)'); ylabel('Command (m/min)');
title('Puller-Speed Commands'); xlim([10 time(end)]); grid on;

sgtitle('Station 4 — Architecture Overlay Comparison');
exportgraphics(fig2, fullfile(figures_dir, ...
    'Fig_Controller_Architecture_Overlay.png'), 'Resolution', 300);

%% Figure 3: quantitative comparison
fig3 = figure('Name', 'Architecture Comparison — Metrics', ...
    'Position', [120 50 980 850]);

subplot(3, 1, 1);
bar([results.peak_error] * 1000); hold on;
yline(d_warn * 1000, 'r--', '50 micrometre tolerance', ...
    'LineWidth', 1.2);
set(gca, 'XTick', 1:n_cases, 'XTickLabel', {architectures.id});
ylabel('Peak absolute error (micrometres)');
title('Peak Error in First 40 s After Sensor Arrival'); grid on;

subplot(3, 1, 2);
bar([results.full_peak_error] * 1000); hold on;
yline(d_warn * 1000, 'r--', '50 micrometre tolerance', ...
    'LineWidth', 1.2);
set(gca, 'XTick', 1:n_cases, 'XTickLabel', {architectures.id});
set(gca, 'YScale', 'log');
ylabel('Peak error (micrometres)');
title('Full Post-Arrival Peak Error — Logarithmic Scale'); grid on;

subplot(3, 1, 3);
bar([results.full_out_of_spec_pct]);
set(gca, 'XTick', 1:n_cases, 'XTickLabel', {architectures.id});
ylabel('Out-of-specification samples (%)');
xlabel('Controller architecture');
title('Full Post-Arrival Specification Violations'); grid on;

sgtitle('Station 4 — Controller Architecture Metrics');
exportgraphics(fig3, fullfile(figures_dir, ...
    'Fig_Controller_Architecture_Metrics.png'), 'Resolution', 300);

save(fullfile(figures_dir, 'controller_architecture_results.mat'), ...
    'results', 'architectures', 'all_data', 'summary_table', ...
    'actual_flow_step', 'feedforward_estimate');
writetable(summary_table, fullfile(figures_dir, ...
    'controller_architecture_results.csv'));

fprintf('Saved architecture comparison outputs to:\n  %s\n', figures_dir);

%% =========================================================
%% Local functions
%% =========================================================
function [data, result] = run_architecture_case(arch, time, params, ...
    d_target, T_bath_SP, hyst_bath, T_bath_init, sigma_d, ...
    sigma_bath, dist_time, d_warn, actual_flow_step, ...
    feedforward_estimate)

Ts = params.Ts;
N_steps = numel(time);

rng(42);
noise_d = sigma_d * randn(N_steps, 1);
noise_bath = sigma_bath * randn(N_steps, 1);

data.d_measured = zeros(N_steps, 1);
data.d_actual = zeros(N_steps, 1);
data.v_pull_cmd = zeros(N_steps, 1);
data.v_pull_act = zeros(N_steps, 1);
data.delta_v_ff = zeros(N_steps, 1);
data.delta_v_fb = zeros(N_steps, 1);
data.d_hat = zeros(N_steps, 1);

plant_delay_buffer = zeros(params.N_delay, 1);
plant_delay_ptr = 1;

d_plant = 0;
v_motor = params.v_pull_nom;
T_bath_cur = T_bath_init;
cooling_fan = 0;

if strcmp(arch.controller, 'smith')
    ctrl_state = struct( ...
        'd_model', 0, ...
        'delay_buffer', zeros(params.N_model, 1), ...
        'buf_ptr', 1, 'I', 0, 'D_filt', 0, ...
        'd_hat_prev', 0, 'v_pull_prev', params.v_pull_nom, ...
        'e_prev', 0);
else
    ctrl_state = struct('I', 0, 'D_filt', 0, ...
        'd_measured_prev', d_target, ...
        'v_pull_prev', params.v_pull_nom);
end

for k = 1:N_steps
    t = time(k);
    if t >= dist_time
        flow_actual = actual_flow_step;
    else
        flow_actual = 0;
    end

    if arch.use_feedforward && t >= dist_time
        flow_est = feedforward_estimate;
    else
        flow_est = 0;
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

    if strcmp(arch.controller, 'smith')
        [v_cmd, ctrl_state, terms] = ...
            smith_predictor_pid_feedforward(d_measured, d_target, ...
            flow_est, ctrl_state, params);
    else
        [v_cmd, ctrl_state, terms] = plain_pid_feedforward( ...
            d_measured, d_target, flow_est, ctrl_state, params);
    end

    data.d_measured(k) = d_measured;
    data.d_actual(k) = d_plant;
    data.v_pull_cmd(k) = v_cmd;
    data.v_pull_act(k) = v_motor;
    data.delta_v_ff(k) = terms.delta_v_ff;
    data.delta_v_fb(k) = terms.delta_v_fb;
    data.d_hat(k) = terms.d_hat;
end

arrival_time = dist_time + params.theta;
idx_start = find(time >= arrival_time, 1, 'first');
idx_end = find(time >= arrival_time + 40, 1, 'first');
if isempty(idx_end), idx_end = N_steps; end

eval_error = abs(data.d_measured(idx_start:idx_end) - d_target);
[peak_error, peak_idx] = max(eval_error);
full_error = abs(data.d_measured(idx_start:end) - d_target);
full_peak_error = max(full_error);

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
full_out_of_spec_pct = 100 * mean(full_error > d_warn);
final_error = abs(data.d_measured(final_idx) - d_target);
final_max_error = max(final_error);
peak_pass = peak_error <= d_warn;
settle_pass = ~isnan(settling_time) && settling_time <= 15;
stability_pass = final_max_error <= d_warn;

if peak_pass && settle_pass && stability_pass
    verdict = 'PASS';
elseif stability_pass && (peak_pass || settle_pass)
    verdict = 'PARTIAL';
else
    verdict = 'FAIL';
end

result = struct( ...
    'id', arch.id, 'name', arch.name, ...
    'controller', arch.controller, ...
    'feedforward', arch.use_feedforward, ...
    'Kp', params.Kp_pid, 'Ki', params.Ki_pid, ...
    'Kd', params.Kd_pid, 'peak_error', peak_error, ...
    'full_peak_error', full_peak_error, ...
    'settling_time', settling_time, ...
    'out_of_spec_pct', out_of_spec_pct, ...
    'full_out_of_spec_pct', full_out_of_spec_pct, ...
    'final_mean', mean(data.d_measured(final_idx)), ...
    'final_std', std(data.d_measured(final_idx)), ...
    'final_max_error', final_max_error, ...
    'max_abs_command', max(abs(data.v_pull_cmd)), ...
    'verdict', verdict);
end
