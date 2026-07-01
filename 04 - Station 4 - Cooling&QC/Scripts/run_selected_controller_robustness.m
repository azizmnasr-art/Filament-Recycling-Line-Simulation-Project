%% =========================================================
%% STATION 4 — Selected-Controller Robustness Sweep
%% =========================================================
% Tests the final feedforward + PID + Smith Predictor architecture while
% holding all controller and internal-model parameters fixed.
%
% Fixed selected gains: Kp = 4.0, Ki = 5.0, Kd = 0.8
% Fixed Smith-model delay: 10.74 s
% Swept plant parameter: actual transport delay, 7.0 to 15.0 s
%
% Two fixed feedforward-quality cases are evaluated:
%   R1 — actual 5% flow, estimated 5% flow
%   R2 — actual 5% flow, estimated 4% flow
%% =========================================================

clear; clc; close all;
init_cooling_params;

% Explicitly retain the selected controller gains.
Kp_pid = 4.0;
Ki_pid = 5.0;
Kd_pid = 0.8;

theta_model = 10.74;
N_model = round(theta_model / Ts);

base_params = struct( ...
    'Ts', Ts, 'K_d', K_d, 'tau_d', tau_d, 'theta', theta, ...
    'N_delay', N_delay, 'tau_motor', tau_motor, ...
    'v_pull_min', v_pull_min, 'v_pull_max', v_pull_max, ...
    'v_pull_nom', v_pull_nom, ...
    'K_model', K_d, 'tau_model', tau_d, ...
    'theta_model', theta_model, 'N_model', N_model, ...
    'Kp_pid', Kp_pid, 'Ki_pid', Ki_pid, 'Kd_pid', Kd_pid, ...
    'tau_f', tau_f, 'rho_poly', rho_poly, 'Cp_poly', Cp_poly, ...
    'd_target', d_target, 'T_die', T_die, ...
    'm_water', m_water, 'Cp_water', Cp_water, ...
    'h_bath', h_bath, 'A_bath', A_bath, ...
    'Q_filament', Q_filament, 'Q_cooling', Q_cooling, ...
    'T_ambient', T_ambient);

theta_sweep = sort(unique([(7.0:0.5:15.0)'; theta_model]));
actual_flow_step = 0.05;

ff_cases = struct( ...
    'id', {'R1', 'R2'}, ...
    'name', {'Perfect 5% feedforward', '4% estimate for actual 5%'}, ...
    'flow_estimate', {0.05, 0.04});

n_delays = numel(theta_sweep);
n_cases = numel(ff_cases);

empty_result = struct( ...
    'case_id', '', 'case_name', '', 'theta_actual', NaN, ...
    'theta_mismatch_pct', NaN, 'peak_error_40s', NaN, ...
    'full_peak_error', NaN, 'settling_time', NaN, ...
    'out_of_spec_40s_pct', NaN, 'full_out_of_spec_pct', NaN, ...
    'final_mean', NaN, 'final_std', NaN, ...
    'final_max_error', NaN, 'max_command', NaN, ...
    'bounded', false, 'verdict', '');
results = repmat(empty_result, n_delays * n_cases, 1);
representative_data = cell(n_cases, 3);
representative_delays = [7.0, 10.5, 15.0];

fprintf('\n=== Selected-Controller Robustness Sweep ===\n');
fprintf('Controller gains Kp/Ki/Kd: %.1f / %.1f / %.1f\n', ...
    Kp_pid, Ki_pid, Kd_pid);
fprintf('Fixed Smith-model delay: %.2f s\n', theta_model);
fprintf('Actual delay sweep: %.1f to %.1f s\n\n', ...
    theta_sweep(1), theta_sweep(end));

result_idx = 0;
for case_idx = 1:n_cases
    ff_case = ff_cases(case_idx);
    fprintf('%s — %s\n', ff_case.id, ff_case.name);
    fprintf(' Delay | Peak40 | FullPeak | FinalMax | OOS Full | Bounded | Verdict\n');
    fprintf('----------------------------------------------------------------------\n');

    for delay_idx = 1:n_delays
        theta_actual = theta_sweep(delay_idx);
        params = base_params;
        params.theta = theta_actual;
        params.N_delay = round(theta_actual / Ts);

        [data, result] = run_selected_robustness_case( ...
            time, params, d_target, T_bath_SP, hyst_bath, ...
            T_bath_init, sigma_d, sigma_bath, dist_time, d_warn, ...
            actual_flow_step, ff_case.flow_estimate, ff_case);

        result_idx = result_idx + 1;
        results(result_idx) = result;

        rep_idx = find(abs(representative_delays - theta_actual) < 1e-9, 1);
        if ~isempty(rep_idx)
            representative_data{case_idx, rep_idx} = data;
        end

        fprintf(' %5.2f | %7.4f | %8.4f | %8.4f | %8.2f | %7s | %s\n', ...
            theta_actual, result.peak_error_40s, ...
            result.full_peak_error, result.final_max_error, ...
            result.full_out_of_spec_pct, string(result.bounded), ...
            result.verdict);
    end
    fprintf('\n');
end

%% Results table
summary_table = struct2table(results);
disp(summary_table(:, {'case_id', 'theta_actual', ...
    'theta_mismatch_pct', 'peak_error_40s', 'full_peak_error', ...
    'final_max_error', 'full_out_of_spec_pct', 'bounded', 'verdict'}));

script_dir = fileparts(mfilename('fullpath'));
figures_dir = fullfile(script_dir, '..', 'Figures');
if ~exist(figures_dir, 'dir'), mkdir(figures_dir); end

colors = lines(n_cases);

%% Figure 1: robustness metrics
fig1 = figure('Name', 'Selected Controller Robustness', ...
    'Position', [80 50 1100 900]);

subplot(2, 2, 1);
for case_idx = 1:n_cases
    mask = strcmp({results.case_id}, ff_cases(case_idx).id);
    plot([results(mask).theta_actual], ...
        [results(mask).peak_error_40s] * 1000, '-o', ...
        'Color', colors(case_idx, :), 'LineWidth', 1.4); hold on;
end
yline(d_warn * 1000, 'r--', '50 micrometre limit');
ylabel('Peak error (micrometres)');
title('Peak Error in First 40 s After Arrival'); grid on;

subplot(2, 2, 2);
for case_idx = 1:n_cases
    mask = strcmp({results.case_id}, ff_cases(case_idx).id);
    plot([results(mask).theta_actual], ...
        [results(mask).final_max_error] * 1000, '-s', ...
        'Color', colors(case_idx, :), 'LineWidth', 1.4); hold on;
end
yline(d_warn * 1000, 'r--', '50 micrometre limit');
ylabel('Final maximum error (micrometres)');
title('Maximum Error in Final 10 s'); grid on;

subplot(2, 2, 3);
for case_idx = 1:n_cases
    mask = strcmp({results.case_id}, ff_cases(case_idx).id);
    plot([results(mask).theta_actual], ...
        [results(mask).full_out_of_spec_pct], '-d', ...
        'Color', colors(case_idx, :), 'LineWidth', 1.4); hold on;
end
ylabel('Out-of-specification samples (%)');
xlabel('Actual transport delay (s)');
title('Full Post-Arrival Specification Violations'); grid on;

subplot(2, 2, 4);
for case_idx = 1:n_cases
    mask = strcmp({results.case_id}, ff_cases(case_idx).id);
    bounded_values = double([results(mask).bounded]);
    stairs([results(mask).theta_actual], bounded_values, ...
        'Color', colors(case_idx, :), 'LineWidth', 1.8); hold on;
end
ylim([-0.1 1.1]); yticks([0 1]); yticklabels({'No', 'Yes'});
ylabel('Bounded'); xlabel('Actual transport delay (s)');
title('Bounded-Response Check'); grid on;

legend({ff_cases.name}, 'Location', 'southoutside', ...
    'Orientation', 'horizontal');
sgtitle(sprintf(['Station 4 — Selected Controller Robustness ' ...
    '(Kp=%.1f, Ki=%.1f, Kd=%.1f)'], Kp_pid, Ki_pid, Kd_pid));
exportgraphics(fig1, fullfile(figures_dir, ...
    'Fig_Selected_Controller_Robustness.png'), 'Resolution', 300);

%% Figure 2: representative diameter responses
fig2 = figure('Name', 'Selected Controller Robustness Responses', ...
    'Position', [70 40 1250 850]);

for case_idx = 1:n_cases
    for rep_idx = 1:numel(representative_delays)
        plot_idx = (case_idx - 1) * numel(representative_delays) + rep_idx;
        subplot(n_cases, numel(representative_delays), plot_idx);
        d = representative_data{case_idx, rep_idx};
        plot(time, d.d_measured, 'Color', colors(case_idx, :), ...
            'LineWidth', 0.8); hold on;
        yline(d_target, 'k--');
        yline(d_target + d_warn, 'r--');
        yline(d_target - d_warn, 'r--');
        xline(dist_time + representative_delays(rep_idx), 'g:');
        title(sprintf('%s, theta=%.1f s', ...
            ff_cases(case_idx).id, representative_delays(rep_idx)));
        xlabel('Time (s)'); ylabel('Diameter (mm)');
        xlim([10 time(end)]); grid on;

        local_data = d.d_measured(time >= 10);
        lower_limit = min(1.68, min(local_data) - 0.02);
        upper_limit = max(1.82, max(local_data) + 0.02);
        ylim([lower_limit upper_limit]);
    end
end

sgtitle('Station 4 — Representative Selected-Controller Delay Responses');
exportgraphics(fig2, fullfile(figures_dir, ...
    'Fig_Selected_Controller_Robustness_Responses.png'), ...
    'Resolution', 300);

save(fullfile(figures_dir, ...
    'selected_controller_robustness_results.mat'), ...
    'results', 'summary_table', 'theta_sweep', 'ff_cases', ...
    'representative_data');
writetable(summary_table, fullfile(figures_dir, ...
    'selected_controller_robustness_results.csv'));

fprintf('Saved selected-controller robustness outputs to:\n  %s\n', ...
    figures_dir);

%% =========================================================
%% Local simulation function
%% =========================================================
function [data, result] = run_selected_robustness_case( ...
    time, params, d_target, T_bath_SP, hyst_bath, T_bath_init, ...
    sigma_d, sigma_bath, dist_time, d_warn, actual_flow_step, ...
    estimated_flow_step, ff_case)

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

for k = 1:N_steps
    t = time(k);
    if t >= dist_time
        flow_actual = actual_flow_step;
        flow_estimate = estimated_flow_step;
    else
        flow_actual = 0;
        flow_estimate = 0;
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
        flow_estimate, ctrl_state, params);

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

error_abs = abs(data.d_measured - d_target);
eval_error = error_abs(idx_start:idx_end);
full_error = error_abs(idx_start:end);
[peak_error_40s, peak_idx] = max(eval_error);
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
final_error = error_abs(final_idx);
bounded_start = find(time >= 40, 1, 'first');
bounded = all(isfinite(data.d_actual)) && ...
    max(abs(data.d_actual(bounded_start:end))) < 0.5;

transient_pass = peak_error_40s <= d_warn;
settling_pass = ~isnan(settling_time) && settling_time <= 15;
final_pass = max(final_error) <= d_warn;

if bounded && transient_pass && settling_pass && final_pass
    verdict = 'PASS';
elseif bounded && final_pass
    verdict = 'PARTIAL';
else
    verdict = 'FAIL';
end

result = struct( ...
    'case_id', ff_case.id, 'case_name', ff_case.name, ...
    'theta_actual', params.theta, ...
    'theta_mismatch_pct', 100 * ...
        (params.theta - params.theta_model) / params.theta_model, ...
    'peak_error_40s', peak_error_40s, ...
    'full_peak_error', full_peak_error, ...
    'settling_time', settling_time, ...
    'out_of_spec_40s_pct', 100 * mean(eval_error > d_warn), ...
    'full_out_of_spec_pct', 100 * mean(full_error > d_warn), ...
    'final_mean', mean(data.d_measured(final_idx)), ...
    'final_std', std(data.d_measured(final_idx)), ...
    'final_max_error', max(final_error), ...
    'max_command', max(data.v_pull_cmd), ...
    'bounded', bounded, 'verdict', verdict);
end
