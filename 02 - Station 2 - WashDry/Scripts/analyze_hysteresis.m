%% =========================================================
%% WASH/DRY STATION — ON/OFF Hysteresis Analysis
%% =========================================================
%% Generates a zoomed plot of the dryer temperature showing
%% the characteristic ON/OFF cycling behavior.
%% =========================================================

clear; clc; close all;

%% --- Parameters ---
T_ambient = 25;       % °C
T_SP = 60;            % °C — setpoint
T_hyst = 3;           % °C — hysteresis half-band
m = 0.8;              % kg
Cp = 450;             % J/(kg·°C)
Q_max = 500;          % W
h = 12;               % W/(m²·°C)
A = 0.03;             % m²

Ts = 0.1;             % s
T_sim = 600;          % s — 10 minutes

%% --- Simulation ---
t = 0:Ts:T_sim;
N = length(t);

T = zeros(N, 1);
T(1) = T_ambient;
heater = zeros(N, 1);
heater_state = 0;

for k = 2:N
    % ON/OFF with hysteresis
    if T(k-1) < (T_SP - T_hyst)
        heater_state = 1;
    elseif T(k-1) > (T_SP + T_hyst)
        heater_state = 0;
    end
    heater(k) = heater_state;

    % Thermal dynamics
    Q_in = Q_max * heater_state;
    Q_loss = h * A * (T(k-1) - T_ambient);
    dT = (Q_in - Q_loss) / (m * Cp);
    T(k) = T(k-1) + dT * Ts;
end

%% --- Plot: Full Timeline ---
figure('Name', 'ON/OFF Hysteresis Analysis', ...
       'Position', [100, 100, 1000, 600], 'Color', 'w');

subplot(2, 1, 1);
plot(t, T, 'r', 'LineWidth', 1.5); hold on;
yline(T_SP, 'b--', 'Setpoint', 'LineWidth', 1.5);
yline(T_SP + T_hyst, 'Color', [0.5 0.5 1], 'LineStyle', ':', ...
      'Label', sprintf('SP + %d°C', T_hyst), 'LineWidth', 1);
yline(T_SP - T_hyst, 'Color', [0.5 0.5 1], 'LineStyle', ':', ...
      'Label', sprintf('SP - %d°C', T_hyst), 'LineWidth', 1);

% Shade heater ON periods
for k = 2:N
    if heater(k) == 1
        patch([t(k-1), t(k), t(k), t(k-1)], ...
              [20, 20, 80, 80], [1 0.9 0.9], ...
              'EdgeColor', 'none', 'FaceAlpha', 0.3);
    end
end

ylabel('Temperature (°C)');
title('Dryer Temperature — ON/OFF Hysteresis Control (Full Timeline)', 'FontSize', 13);
legend('Temperature', 'Setpoint', 'Location', 'southeast');
grid on; xlim([0 T_sim]);
ylim([20 80]);

% --- Subplot 2: Zoomed into steady-state cycling ---
subplot(2, 1, 2);

% Find when temperature first reaches setpoint
idx_ss = find(T >= T_SP, 1, 'first');
if isempty(idx_ss)
    idx_ss = round(N * 0.6);
end
t_zoom_start = t(idx_ss);
t_zoom_end = min(t_zoom_start + 120, T_sim);  % 2 minutes of cycling

plot(t, T, 'r', 'LineWidth', 2); hold on;
yline(T_SP, 'b--', 'Setpoint', 'LineWidth', 1.5);
yline(T_SP + T_hyst, 'Color', [0.3 0.3 0.8], 'LineStyle', '--', ...
      'Label', sprintf('SP + %d°C (OFF)', T_hyst), 'LineWidth', 1.5);
yline(T_SP - T_hyst, 'Color', [0.3 0.3 0.8], 'LineStyle', '--', ...
      'Label', sprintf('SP - %d°C (ON)', T_hyst), 'LineWidth', 1.5);

% Shade heater ON periods in zoom window
idx_start = find(t >= t_zoom_start, 1);
idx_end = find(t >= t_zoom_end, 1);
for k = idx_start:idx_end
    if heater(k) == 1
        patch([t(k-1), t(k), t(k), t(k-1)], ...
              [T_SP-6, T_SP-6, T_SP+6, T_SP+6], [1 0.85 0.85], ...
              'EdgeColor', 'none', 'FaceAlpha', 0.4);
    end
end

ylabel('Temperature (°C)');
xlabel('Time (s)');
title('Zoomed: Steady-State ON/OFF Cycling (Hysteresis Band)', 'FontSize', 13);
grid on;
xlim([t_zoom_start, t_zoom_end]);
ylim([T_SP - 6, T_SP + 6]);

% Annotate
text(t_zoom_start + 5, T_SP + 4.5, 'Shaded = Heater ON', ...
     'Color', [0.8 0.2 0.2], 'FontSize', 10, 'FontWeight', 'bold');

% Save
saveas(gcf, 'wash_dry_hysteresis_analysis.png');
fprintf('Figure saved: wash_dry_hysteresis_analysis.png\n');

%% --- Calculate cycling metrics ---
% Find heater toggle points
toggles = find(diff(heater) ~= 0);
if length(toggles) >= 4
    % Measure from steady-state toggles (skip first few during heat-up)
    ss_toggles = toggles(toggles > idx_ss);
    if length(ss_toggles) >= 3
        periods = diff(t(ss_toggles(1:2:end)));
        mean_period = mean(periods);
        fprintf('\n=== Hysteresis Cycling Analysis ===\n');
        fprintf('Number of heater cycles (steady-state): %d\n', length(periods));
        fprintf('Mean cycle period: %.1f s\n', mean_period);
        fprintf('Cycling frequency: %.4f Hz\n', 1/mean_period);
        fprintf('Temperature range: [%.1f, %.1f]°C\n', T_SP-T_hyst, T_SP+T_hyst);
    end
end