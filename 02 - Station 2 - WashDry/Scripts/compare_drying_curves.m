%% =========================================================
%% WASH/DRY STATION — Drying Curve Comparison (PLA vs PETG)
%% =========================================================
%% Generates overlay plots comparing PLA and PETG drying
%% performance at their respective temperature setpoints.
%% =========================================================

clear; clc; close all;

%% --- Common Parameters ---
T_ambient = 25;
M_initial = 0.15;
k_dry = 5e-4;

% PLA recipe
T_SP_PLA = 60;
M_target_PLA = 0.001;

% PETG recipe
T_SP_PETG = 65;
M_target_PETG = 0.0002;

%% --- Analytical Drying Curves (at constant temperature) ---
t_max = 600;  % 10 minutes
t = 0:0.1:t_max;

% Effective drying rate at setpoint temperature
k_eff_PLA = k_dry * (T_SP_PLA - T_ambient);   % = 5e-4 × 35 = 0.0175
k_eff_PETG = k_dry * (T_SP_PETG - T_ambient);  % = 5e-4 × 40 = 0.02

M_PLA = M_initial * exp(-k_eff_PLA * t);
M_PETG = M_initial * exp(-k_eff_PETG * t);

% Time to reach target
t_target_PLA = -log(M_target_PLA / M_initial) / k_eff_PLA;
t_target_PETG = -log(M_target_PETG / M_initial) / k_eff_PETG;

%% --- Plot ---
figure('Name', 'Drying Curve Comparison', ...
       'Position', [100, 100, 900, 600], 'Color', 'w');

% Linear scale
subplot(2, 1, 1);
plot(t, M_PLA * 100, 'b-', 'LineWidth', 2); hold on;
plot(t, M_PETG * 100, 'r-', 'LineWidth', 2);
yline(M_target_PLA * 100, 'b--', sprintf('PLA target (%.1f%%)', M_target_PLA*100), ...
      'LineWidth', 1.5);
yline(M_target_PETG * 100, 'r--', sprintf('PETG target (%.2f%%)', M_target_PETG*100), ...
      'LineWidth', 1.5);

% Mark target crossing times
plot(t_target_PLA, M_target_PLA * 100, 'bo', 'MarkerSize', 10, 'MarkerFaceColor', 'b');
plot(t_target_PETG, M_target_PETG * 100, 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');

xlabel('Drying Time (s)');
ylabel('Moisture Content (%)');
title('Drying Curves: PLA vs PETG (Linear Scale)', 'FontSize', 13);
legend(sprintf('PLA at %d°C', T_SP_PLA), ...
       sprintf('PETG at %d°C', T_SP_PETG), ...
       'Location', 'northeast');
grid on; xlim([0 t_max]);

% Log scale (better for seeing approach to target)
subplot(2, 1, 2);
semilogy(t, M_PLA * 100, 'b-', 'LineWidth', 2); hold on;
semilogy(t, M_PETG * 100, 'r-', 'LineWidth', 2);
yline(M_target_PLA * 100, 'b--', sprintf('PLA target (%.1f%%)', M_target_PLA*100), ...
      'LineWidth', 1.5);
yline(M_target_PETG * 100, 'r--', sprintf('PETG target (%.2f%%)', M_target_PETG*100), ...
      'LineWidth', 1.5);

% Mark target crossing times
plot(t_target_PLA, M_target_PLA * 100, 'bo', 'MarkerSize', 10, 'MarkerFaceColor', 'b');
plot(t_target_PETG, M_target_PETG * 100, 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');

% Add time annotations
text(t_target_PLA + 10, M_target_PLA * 100 * 3, ...
     sprintf('t = %.0f s\n(%.1f min)', t_target_PLA, t_target_PLA/60), ...
     'Color', 'b', 'FontSize', 10, 'FontWeight', 'bold');
text(t_target_PETG + 10, M_target_PETG * 100 * 3, ...
     sprintf('t = %.0f s\n(%.1f min)', t_target_PETG, t_target_PETG/60), ...
     'Color', 'r', 'FontSize', 10, 'FontWeight', 'bold');

xlabel('Drying Time (s)');
ylabel('Moisture Content (%) — Log Scale');
title('Drying Curves: PLA vs PETG (Logarithmic Scale)', 'FontSize', 13);
legend(sprintf('PLA: k_{eff} = %.4f s^{-1} at %d°C', k_eff_PLA, T_SP_PLA), ...
       sprintf('PETG: k_{eff} = %.4f s^{-1} at %d°C', k_eff_PETG, T_SP_PETG), ...
       'Location', 'northeast');
grid on; xlim([0 t_max]);

% Save
saveas(gcf, 'wash_dry_drying_comparison.png');
fprintf('Figure saved: wash_dry_drying_comparison.png\n');

%% --- Summary Table ---
fprintf('\n=== Drying Curve Comparison ===\n');
fprintf('%-15s %-10s %-10s\n', 'Parameter', 'PLA', 'PETG');
fprintf('%-15s %-10d %-10d\n', 'SP (°C)', T_SP_PLA, T_SP_PETG);
fprintf('%-15s %-10.4f %-10.4f\n', 'k_eff (1/s)', k_eff_PLA, k_eff_PETG);
fprintf('%-15s %-10.3f %-10.4f\n', 'M target (%)', M_target_PLA*100, M_target_PETG*100);
fprintf('%-15s %-10.0f %-10.0f\n', 't to target (s)', t_target_PLA, t_target_PETG);
fprintf('%-15s %-10.1f %-10.1f\n', 't to target (min)', t_target_PLA/60, t_target_PETG/60);