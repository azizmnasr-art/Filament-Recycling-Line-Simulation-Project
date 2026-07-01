%% =========================================================
%% EXTRUDER STATION — Main Simulation Script
%% =========================================================
%% Runs the 4-zone PID-controlled extruder with:
%%   - Startup SFC (IDLE → PREHEAT → SOAK → RUNNING)
%%   - Coupled thermal plant model
%%   - Viscous dissipation disturbance
%%   - Optional recipe change (PLA → PETG) mid-run
%%   - Optional screw speed disturbance
%% =========================================================

clear; clc; close all;

%% --- Load Parameters ---
init_extruder_params;

%% --- SELECT TEST SCENARIO ---
% Options: 'preheat_pla', 'recipe_change', 'screw_disturbance',
%          'coupling_test', 'anti_windup_comparison'
scenario = 'anti_winup_comparison';
fprintf('\n=== Running scenario: %s ===\n\n', scenario);

%% --- Scenario-Specific Settings ---
switch scenario
    case 'preheat_pla'
        T_sim = 2400;  recipe = 'PLA';  SP = SP_PLA;
        enable_visc = false;   recipe_change_time = Inf;
        screw_disturbance_time = Inf;

    case 'recipe_change'
        T_sim = 3600;  recipe = 'PLA→PETG';  SP = SP_PLA;
        enable_visc = false;   recipe_change_time = 1200;
        screw_disturbance_time = Inf;

    case 'screw_disturbance'
        T_sim = 2400;  recipe = 'PLA';  SP = SP_PLA;
        enable_visc = true;   recipe_change_time = Inf;
        screw_disturbance_time = 1500;  % Step screw from 100→130 RPM

    case 'coupling_test'
        T_sim = 2400;  recipe = 'PLA';  SP = SP_PLA;
        enable_visc = false;  recipe_change_time = Inf;
        screw_disturbance_time = Inf;
        % Will step Zone 2 SP by +20°C at t=1200 to show coupling

    case 'anti_windup_comparison'
        T_sim = 1200;  recipe = 'PLA';  SP = SP_PLA;
        enable_visc = false;  recipe_change_time = Inf;
        screw_disturbance_time = Inf;
end

%% --- Recompute time vector ---
t = 0:Ts:T_sim;
N = length(t);

%% --- Pre-allocate Logging Arrays ---
T_log      = zeros(N, 4);   % Zone temperatures (true)
T_meas_log = zeros(N, 4);   % Measured temperatures (with noise)
u_log      = zeros(N, 4);   % PID output (duty cycles)
e_log      = zeros(N, 4);   % Error signals
SP_log     = zeros(N, 4);   % Setpoints (may change mid-run)
state_log  = zeros(N, 1);   % SFC state
screw_log  = zeros(N, 1);   % Screw speed (RPM)
Q_visc_log = zeros(N, 4);   % Viscous dissipation per zone

%% --- Initial Conditions ---
T = ones(4,1) * T_ambient;        % All zones at ambient
T_meas = T;                        % Measured = true at start
I_acc = zeros(4,1);                % Integral accumulators
PV_prev = T;                       % Previous PV (for derivative)
D_filt = zeros(4,1);               % Filtered derivative

% SFC state
sfc_state = 0;      % 0=IDLE, 1=PREHEAT, 2=SOAK, 3=RUNNING, 4=SHUTDOWN
preheat_timer = 0;  % Time all zones have been within band
soak_timer = 0;     % Soak elapsed time
screw_rpm = 0;      % Current screw speed

% Sensor noise
rng(42);
noise = temp_noise_std * randn(N, 4);

% Active setpoints (may change during simulation)
SP_active = SP;

%% --- System Start Command ---
system_start = true;   % Start immediately

%% =========================================================
%% MAIN SIMULATION LOOP
%% =========================================================
for k = 1:N

    %% --- Scenario-specific events ---
    % Recipe change
    if strcmp(scenario, 'recipe_change') && t(k) >= recipe_change_time
        SP_active = SP_PETG;
    end

    % Coupling test: step Zone 2 SP at t=1200
    if strcmp(scenario, 'coupling_test') && t(k) >= 1200
        SP_active(2) = SP_PLA(2) + 20;  % Step Zone 2 by +20°C
    end

    % Screw disturbance: increase RPM at specified time
    if strcmp(scenario, 'screw_disturbance') && t(k) >= screw_disturbance_time
        screw_speed = 130;  % Step from 100 to 130 RPM
    else
        screw_speed = screw_speed_nominal;
    end

    %% --- SFC (Startup Sequencing) ---
    switch sfc_state
        case 0  % IDLE
            screw_rpm = 0;
            if system_start
                sfc_state = 1;  % → PREHEAT
                preheat_timer = 0;
            end

        case 1  % PREHEAT
            screw_rpm = 0;
            % Check: are ALL zones within ±band of SP?
            all_in_band = all(abs(T_meas - SP_active') < preheat_band);
            if all_in_band
                preheat_timer = preheat_timer + Ts;
            else
                preheat_timer = 0;  % Reset if any zone leaves band
            end
            % Transition: all zones stable for hold_time
            if preheat_timer >= preheat_hold_time
                sfc_state = 2;  % → SOAK
                soak_timer = 0;
            end

        case 2  % SOAK
            screw_rpm = 0;
            soak_timer = soak_timer + Ts;
            if soak_timer >= soak_duration
                sfc_state = 3;  % → RUNNING
            end

        case 3  % RUNNING
            screw_rpm = screw_speed;
    end

    %% --- Compute Viscous Dissipation ---
    if enable_visc && screw_rpm > 0
        omega_norm = screw_rpm / screw_speed_nominal;
        Q_visc = Q_visc_nominal' * omega_norm^2;
    else
        Q_visc = zeros(4,1);
    end

    %% --- Sensor Model (add noise + filter) ---
    T_meas = T + noise(k,:)';
    % Simple first-order sensor lag (optional, small effect)
    % T_meas = T_meas_prev + (Ts/tau_sensor)*(T + noise(k,:)' - T_meas_prev);

    %% --- Run 4× PID Controllers ---
    u = zeros(4,1);
    e = zeros(4,1);
    for z = 1:4
        [u(z), I_acc(z), D_filt(z), e(z)] = extruder_pid( ...
            SP_active(z), T_meas(z), ...
            I_acc(z), PV_prev(z), D_filt(z), ...
            Kp(z), Ki(z), Kd(z), Ts, tau_f, u_min, u_max);
    end

    % In IDLE state, force heaters off
    if sfc_state == 0
        u = zeros(4,1);
        I_acc = zeros(4,1);
    end

    %% --- Update Plant ---
    T = extruder_thermal_plant(T, u, Q_visc, params);

    %% --- Store previous PV for derivative ---
    PV_prev = T_meas;

    %% --- Log Data ---
    T_log(k,:)      = T';
    T_meas_log(k,:) = T_meas';
    u_log(k,:)      = u';
    e_log(k,:)      = e';
    SP_log(k,:)     = SP_active;
    state_log(k)    = sfc_state;
    screw_log(k)    = screw_rpm;
    Q_visc_log(k,:) = Q_visc';

end

fprintf('\n=== Simulation complete ===\n');

%% =========================================================
%% PLOT RESULTS
%% =========================================================

zone_names = {'Zone 1 (Feed)', 'Zone 2 (Compression)', ...
              'Zone 3 (Metering)', 'Zone 4 (Die)'};
zone_colors = [0 0.45 0.74; 0.85 0.33 0.10; ...
               0.93 0.69 0.13; 0.49 0.18 0.56];
state_names = {'IDLE','PREHEAT','SOAK','RUNNING','SHUTDOWN'};

figure('Name', ['Extruder — ', scenario], ...
       'Position', [50, 50, 1400, 900], 'Color', 'w');

% --- Subplot 1: SFC State ---
subplot(4, 1, 1);
stairs(t, state_log, 'k', 'LineWidth', 1.5);
yticks(0:4); yticklabels(state_names);
ylabel('State'); grid on; xlim([0 T_sim]); ylim([-0.5, 4.5]);
title(sprintf('Extruder Station — Scenario: %s', scenario), ...
      'FontSize', 14);

% --- Subplot 2: Zone Temperatures ---
subplot(4, 1, 2);
hold on;
temperature_lines = gobjects(1, 4);
for z = 1:4
    temperature_lines(z) = plot(t, T_log(:,z), ...
        'Color', zone_colors(z,:), 'LineWidth', 1.5);
    plot(t, T_meas_log(:, z), ...
        'Color', zone_colors(z, :), 'LineWidth', 0.5, ...
        'HandleVisibility', 'off');
end
for z = 1:4
    yline(SP_log(end,z), '--', sprintf('SP%d', z), ...
          'Color', zone_colors(z,:), 'LineWidth', 1, ...
          'LabelHorizontalAlignment', 'left');
end
ylabel('Temperature (°C)');
title('Zone Temperatures vs Setpoints');
legend(temperature_lines, zone_names, 'Location', 'southeast');
grid on; xlim([0 T_sim]);

% --- Subplot 3: PID Duty Cycles ---
subplot(4, 1, 3);
hold on;
duty_cycle_lines = gobjects(1, 4);
for z = 1:4
    duty_cycle_lines(z) = plot(t, u_log(:,z)*100, ...
        'Color', zone_colors(z,:), 'LineWidth', 1.2);
end
ylabel('Duty Cycle (%)');
title('PID Controller Output (SSR Duty Cycle)');
legend(duty_cycle_lines, zone_names, 'Location', 'northeast');
grid on; xlim([0 T_sim]); ylim([-5, 105]);

% --- Subplot 4: Screw Speed + Viscous Heat ---
subplot(4, 1, 4);
yyaxis left;
plot(t, screw_log, 'k-', 'LineWidth', 1.5);
ylabel('Screw Speed (RPM)');
ylim([0, 160]);

yyaxis right;
plot(t, sum(Q_visc_log, 2), 'r-', 'LineWidth', 1.2);
ylabel('Total Q_{visc} (W)');

xlabel('Time (s)');
title('Screw Speed and Viscous Dissipation');
grid on; xlim([0 T_sim]);

% --- Save ---
timestamp = string(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
saveas(gcf, sprintf('extruder_%s_results_%s.png', scenario, timestamp));
fprintf('Figure saved: extruder_%s_results.png\n', scenario);

%% --- Print Summary ---
fprintf('\n=== Simulation Summary ===\n');
fprintf('Scenario:     %s\n', scenario);
fprintf('Recipe:       %s\n', recipe);
fprintf('Duration:     %.0f s (%.1f min)\n', T_sim, T_sim/60);

% Find when each zone first reaches setpoint
for z = 1:4
    idx = find(abs(T_log(:,z) - SP_log(:,z)) < preheat_band, 1, 'first');
    if ~isempty(idx)
        fprintf('Zone %d reached ±%d°C of SP at t = %.0f s (%.1f min)\n', ...
                z, preheat_band, t(idx), t(idx)/60);
    end
end

% Final temperatures
fprintf('\nFinal temperatures: [%.1f, %.1f, %.1f, %.1f]°C\n', T_log(end,:));
fprintf('Final setpoints:   [%.0f, %.0f, %.0f, %.0f]°C\n', SP_log(end,:));
fprintf('Final errors:      [%.2f, %.2f, %.2f, %.2f]°C\n', ...
        SP_log(end,:) - T_log(end,:));
fprintf('Final duty cycles: [%.1f, %.1f, %.1f, %.1f]%%\n', u_log(end,:)*100);
