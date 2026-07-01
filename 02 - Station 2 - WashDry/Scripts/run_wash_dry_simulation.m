%% =========================================================
%% WASH/DRY STATION — Main Simulation Script
%% =========================================================
%% This script runs the wash/dry batch state machine simulation.
%% Pure MATLAB implementation (no Simulink required).
%% =========================================================

clear; clc; close all;

%% --- Load Parameters ---
init_wash_dry_params;

%% --- SELECT TEST SCENARIO ---
% Options: 'single_batch', 'double_batch', 'petg_comparison', 'timeout_test'
scenario = 'petg_comparison';
fprintf('\n=== Running scenario: %s ===\n\n', scenario);

%% --- Scenario-Specific Setup ---
switch scenario
    case 'single_batch'
        T_sim = 800;        % 13+ minutes for one full cycle
        recipe = 'PLA';

    case 'double_batch'
        T_sim = 1600;       % three back-to-back batches
        recipe = 'PLA';

    case 'petg_comparison'
        T_sim = 1200;       % Longer for PETG
        recipe = 'PETG';
        T_dryer_SP = T_dryer_SP_PETG;
        M_target = M_target_PETG;

    case 'timeout_test'
        T_sim = 1200;
        recipe = 'PLA';
        k_dry = 1e-5;       % Very slow drying → will timeout
end

%% --- Push active recipe into FSM ---
global active_moisture_target active_dryer_temp;
active_moisture_target = M_target;
active_dryer_temp = T_dryer_SP;

%% --- Simulation Setup ---
t = 0:Ts:T_sim;
N = length(t);


% Pre-allocate logging arrays
state_log          = zeros(N, 1);
T_dryer_log        = zeros(N, 1);
moisture_log       = zeros(N, 1);
contamination_log  = zeros(N, 1);
timer_log          = zeros(N, 1);
heater_cmd_log     = zeros(N, 1);
fill_valve_log     = zeros(N, 1);
drain_valve_log    = zeros(N, 1);
agitator_log       = zeros(N, 1);
blower_log         = zeros(N, 1);
transfer_gate_log  = zeros(N, 1);
batch_complete_log = zeros(N, 1);
alarm_log          = zeros(N, 1);

% Initial conditions
state         = 0;     % EMPTY
T_dryer       = T_ambient;  % Start at ambient
moisture      = 0;
contamination = 0;
timer         = 0;
heater_state  = 0;

% Control signals
batch_start      = 0;
extruder_request = 0;

% Noise signals
rng(42);
temp_noise_signal = temp_noise * randn(N, 1);
moisture_noise_signal = moisture_noise * randn(N, 1);

%% --- Run Simulation Loop ---
for k = 1:N

    % --- Control signal timeline ---
    switch scenario
        case 'single_batch'
            % Start batch at t=5s
            if t(k) >= 5 && t(k) < 6
                batch_start = 1;
            else
                batch_start = 0;
            end
            % Extruder requests material when batch is ready
            if state == 5  % READY state
                if timer >= 10
                    extruder_request = 1;
                end
            else
                extruder_request = 0;
            end

        case 'double_batch'
            % First batch at t=5s
            if (t(k) >= 5 && t(k) < 6)
                batch_start = 1;
            % Second batch starts automatically when first is done
            elseif state == 0 && t(k) > 100  % EMPTY after first batch
                batch_start = 1;
            else
                batch_start = 0;
            end
            if state == 5
                extruder_request = 1;
            else
                extruder_request = 0;
            end

        case 'petg_comparison'
            if t(k) >= 5 && t(k) < 6
                batch_start = 1;
            else
                batch_start = 0;
            end
            if state == 5
                extruder_request = 1;
            else
                extruder_request = 0;
            end

        case 'timeout_test'
            if t(k) >= 5 && t(k) < 6
                batch_start = 1;
            else
                batch_start = 0;
            end
            if state == 5
                extruder_request = 1;
            else
                extruder_request = 0;
            end
    end

    % --- Run State Machine ---
    [state, T_dryer, moisture, contamination, ...
     timer, heater_state, ...
     fill_valve, drain_valve, agitator, heater_cmd, blower, ...
     transfer_gate, batch_complete, alarm] = ...
        wash_dry_fsm(state, T_dryer, moisture, contamination, ...
                     timer, heater_state, ...
                     batch_start, extruder_request, Ts);

    % --- Log data ---
    state_log(k)          = state;
    T_dryer_log(k)        = T_dryer + temp_noise_signal(k);  % Add sensor noise to logged temp
    moisture_log(k)       = max(0, moisture + moisture_noise_signal(k) * (moisture > 0.001));
    contamination_log(k)  = contamination;
    timer_log(k)          = timer;
    heater_cmd_log(k)     = heater_cmd;
    fill_valve_log(k)     = fill_valve;
    drain_valve_log(k)    = drain_valve;
    agitator_log(k)       = agitator;
    blower_log(k)         = blower;
    transfer_gate_log(k)  = transfer_gate;
    batch_complete_log(k) = batch_complete;
    alarm_log(k)          = alarm;

end

%% --- PLOT RESULTS ---
state_names = {'EMPTY','FILLING','WASHING','DRAINING','DRYING','READY','RELEASING'};

figure('Name', ['Wash/Dry Station — ', 'Triple Batch'], ...
       'Position', [50, 50, 1200, 900], 'Color', 'w');

% --- Subplot 1: Batch State ---
subplot(4, 1, 1);
stairs(t, state_log, 'k', 'LineWidth', 1.5);
yticks(0:6);
yticklabels(state_names);
ylabel('Batch State');
title(sprintf('Wash/Dry Station Simulation — Scenario: Triple Batch — Recipe: %s', recipe), ...
      'FontSize', 14);
grid on; xlim([0 T_sim]); ylim([-0.5, 6.5]);

% --- Subplot 2: Contamination (Washing) ---
subplot(4, 1, 2);
plot(t, contamination_log * 100, 'Color', [0.8 0.4 0], 'LineWidth', 1.5); hold on;
yline(C_target * 100, 'g--', sprintf('Target (%.0f%%)', C_target*100), ...
      'LineWidth', 1.5, 'LabelVerticalAlignment', 'top');
ylabel('Contamination (%)');
title('Contamination Level (Washing Phase)');
grid on; xlim([0 T_sim]); ylim([0 110]);

% --- Subplot 3: Dryer Temperature ---
subplot(4, 1, 3);
plot(t, T_dryer_log, 'r', 'LineWidth', 1.0); hold on;
yline(T_dryer_SP, 'b--', sprintf('SP = %d°C', T_dryer_SP), 'LineWidth', 1.5);
yline(T_dryer_SP + T_hysteresis, 'Color', [0.5 0.5 1], 'LineStyle', ':', ...
      'Label', sprintf('+%d°C', T_hysteresis));
yline(T_dryer_SP - T_hysteresis, 'Color', [0.5 0.5 1], 'LineStyle', ':', ...
      'Label', sprintf('-%d°C', T_hysteresis));

% Overlay heater ON/OFF as shaded regions
yyaxis right;
area(t, heater_cmd_log * 0.5, 'FaceColor', [1 0.8 0.8], 'EdgeColor', 'none', ...
     'FaceAlpha', 0.3);
ylabel('Heater');
yticks([0 0.5]); yticklabels({'OFF', 'ON'});
ylim([0 1]);

yyaxis left;
ylabel('Temperature (°C)');
title('Dryer Temperature (ON/OFF Hysteresis Control)');
grid on; xlim([0 T_sim]);

% --- Subplot 4: Moisture Content ---
subplot(4, 1, 4);
semilogy(t, moisture_log * 100, 'b', 'LineWidth', 1.5); hold on;
yline(M_target * 100, 'r--', sprintf('Target (%.2f%%)', M_target*100), ...
      'LineWidth', 1.5, 'LabelVerticalAlignment', 'bottom');
ylabel('Moisture (%)');
title('Moisture Content (Drying Phase) — Log Scale');
grid on; xlim([0 T_sim]);
ylim_lower = max(1e-3, M_target * 100 * 0.1);
ylim([ylim_lower, M_initial*100*2]);

% --- Subplot 5: Actuator Commands ---
figure(2);
hold on;
offset = 0;
actuators = {fill_valve_log, drain_valve_log, agitator_log, ...
             heater_cmd_log, blower_log, transfer_gate_log};
act_names = {'Fill Valve', 'Drain Valve', 'Agitator', ...
             'Heater', 'Blower', 'Transfer Gate'};
colors = lines(6);

for i = 1:6
    stairs(t, actuators{i} * 0.8 + (i-1), 'Color', colors(i,:), 'LineWidth', 1.5);
end
yticks(0.4 + (0:5));
yticklabels(act_names);
ylabel('Actuator State');
xlabel('Time (s)');
title('Actuator Commands');
grid on; xlim([0 T_sim]); ylim([-0.2, 6.2]);

% Tighten layout
set(gcf, 'Units', 'normalized');

% Save figure
folder = 'C:\Users\ASUS ROG\Desktop\Project Capstone\';
timestamp = datestr(datetime('now'), 'yyyy-mm-dd_HH-MM-SS');
filename = fullfile(folder, ['wash_dry_' scenario '_results_' timestamp '.png']);
saveas(gcf, filename);
fprintf('\nFigure saved: wash_dry_%s_results.png\n', scenario);

%% --- Print Summary ---
fprintf('\n=== Batch Summary ===\n');
fprintf('Scenario:        %s\n', scenario);
fprintf('Recipe:          %s\n', recipe);
fprintf('Simulation time: %.0f s (%.1f min)\n', T_sim, T_sim/60);

% Find key events from state transitions
state_changes = find(diff(state_log) ~= 0);
if ~isempty(state_changes)
    fprintf('\nState Transitions:\n');
    for i = 1:length(state_changes)
        idx = state_changes(i);
        fprintf('  t = %6.1f s: %s → %s\n', t(idx), ...
                state_names{state_log(idx)+1}, state_names{state_log(idx+1)+1});
    end
end