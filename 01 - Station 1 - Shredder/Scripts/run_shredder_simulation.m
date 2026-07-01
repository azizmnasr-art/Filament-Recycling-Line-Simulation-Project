%% =========================================================
%% SHREDDER STATION — Main Simulation Script
%% =========================================================
%% This script runs the shredder state machine simulation
%% WITHOUT requiring Simulink. Pure MATLAB implementation.
%% =========================================================

clear; clc; close all;

%% --- Load Parameters ---
init_shredder_params;

%% --- SELECT TEST SCENARIO ---
% Options: 'normal', 'single_jam', 'triple_jam', 'variable_feed'
scenario = 'variable_feed';
fprintf('\n=== Running scenario: %s ===\n\n', scenario);

%% --- Simulation Setup ---
t = 0:Ts:T_sim;
N = length(t);

% Pre-allocate arrays
state_log       = zeros(N, 1);
current_log     = zeros(N, 1);
current_noisy_log = zeros(N, 1);
motor_cmd_log   = zeros(N, 1);
speed_cmd_log   = zeros(N, 1);
direction_log   = zeros(N, 1);
alarm_log       = zeros(N, 1);
retry_log       = zeros(N, 1);
hopper_log      = zeros(N, 1);
load_log        = zeros(N, 1);
infeed_log      = zeros(N, 1);

% Initial conditions
state = 0;           % IDLE
current = 0;         % A
retry_count = 0;
jam_timer = 0;
hopper_level = hopper_initial;
infeed_gate = 0;

% System control signals
system_run = 0;
guard_closed = 1;       % Guard is closed (safe)
operator_reset = 0;

% Set random seed for reproducibility
rng(noise_seed);
noise_signal = noise_amplitude * randn(N, 1);

%% --- Run Simulation Loop ---
for k = 1:N
    % --- System control timeline ---
    if t(k) >= 2.0
        system_run = 1;     % Start system at t=2s
    end
    if t(k) >= T_sim - 5
        system_run = 0;     % Stop near end
        infeed_gate = 0;
    end

    % Operator reset for 'triple_jam' scenario
    if strcmp(scenario, 'triple_jam') && t(k) >= 105
        operator_reset = 1;
    else
        operator_reset = 0;
    end

    % --- Generate load torque ---
    load_torque = generate_load_profile(t(k), scenario);

    % --- Motor plant model ---
    [current, current_noisy] = ...
        shredder_motor_plant(motor_cmd_log(max(1,k-1)), ...
                             speed_cmd_log(max(1,k-1)), ...
                             load_torque, current, Ts, noise_signal(k));

    % --- Hopper level dynamics ---
    if motor_cmd_log(max(1,k-1)) > 0 && speed_cmd_log(max(1, k-1)) > 0.6   % Motor running
        shred_out = shred_rate * abs(speed_cmd_log(max(1,k-1)));
    else
        shred_out = 0;
    end

    if infeed_log(max(1,k-1)) > 0  % Infeed gate open
        feed_in = feed_rate;
    else
        feed_in = 0;
    end

    hopper_level = hopper_level + (feed_in - shred_out) * Ts;
    hopper_level = max(0, min(hopper_capacity, hopper_level));

    % --- State Machine ---
    [state, motor_cmd, speed_cmd, direction, alarm, ...
     retry_count, jam_timer, infeed_gate] = ...
        shredder_fsm(state, current_noisy, hopper_level, ...
                     system_run, guard_closed, operator_reset, ...
                     retry_count, jam_timer, Ts, infeed_gate);

    % --- Log data ---
    state_log(k)         = state;
    current_log(k)       = current;
    current_noisy_log(k) = current_noisy;
    motor_cmd_log(k)     = motor_cmd;
    speed_cmd_log(k)     = speed_cmd;
    direction_log(k)     = direction;
    alarm_log(k)         = alarm;
    retry_log(k)         = retry_count;
    hopper_log(k)        = hopper_level;
    load_log(k)          = load_torque;
    infeed_log(k)        = infeed_gate;
end

%% --- PLOT RESULTS ---
state_names = {'IDLE','RUNNING','JAM\_DET','REVERSING','RETRY','FAULT'};

figure('Name', ['Shredder Station — ', scenario], ...
       'Position', [50, 50, 1000, 800], 'Color', 'w');

% Subplot 1: Motor Current
subplot(3, 1, 1);
plot(t, current_noisy_log, 'b', 'LineWidth', 0.5); hold on;
plot(t, current_log, 'Color', [0 0 0.8], 'LineWidth', 1.5);
yline(I_jam, 'r--', 'Jam Threshold', 'LineWidth', 1.5, 'LabelVerticalAlignment', 'bottom');
yline(I_warn, 'Color', [1 0.6 0], 'LineStyle', '--', 'Label', 'Warning', 'LineWidth', 1);
ylabel('Current (A)');
title(sprintf('Shredder Station Simulation — Scenario: %s', scenario), 'FontSize', 14);
legend('Measured (noisy)', 'Actual', 'Location', 'best');
grid on; xlim([0 T_sim]);

% Subplot 2: State
subplot(3, 1, 2);
stairs(t, state_log, 'k', 'LineWidth', 1.5);
yticks(0:5);
yticklabels(state_names);
ylabel('State');
title('State Machine State');
grid on; xlim([0 T_sim]); ylim([-0.5, 5.5]);

% Subplot 3: Motor Command & Direction
subplot(3, 1, 3);
yyaxis left;
stairs(t, speed_cmd_log .* (1 - 2*direction_log), 'b', 'LineWidth', 1.5);
ylabel('Speed Cmd (±1)');
ylim([-1.2, 1.2]);
title('Motor Speed Command');
grid on; xlim([0 T_sim]);


% % Subplot 4: Hopper Level
% subplot(5, 1, 4);
% plot(t, hopper_log, 'Color', [0 0.6 0], 'LineWidth', 1.5); hold on;
% yline(hopper_high, 'm--', 'HIGH', 'LineWidth', 1);
% yline(hopper_low, 'm--', 'LOW', 'LineWidth', 1);
% ylabel('Level (units)');
% xlabel('Time (s)');
% title('Hopper Level');
% grid on; xlim([0 T_sim]); ylim([0 hopper_capacity]);
% 
% % Subplot 5: Alarm Level
% subplot(5, 1, 5);
% stairs(t, alarm_log, 'r', 'LineWidth',1.5);
% ylabel('Alarm Level');
% yticks([0 1 2]); yticklabels({'None','Warning','FAULT'});
% xlabel('Time (s)');
% title('Alarm Level');
% grid on; xlim([0 T_sim]); ylim([0 2]);


% Save figure
saveas(gcf, sprintf('shredder_%s_results.png', scenario));
fprintf('\nFigure saved: shredder_%s_results.png\n', scenario);