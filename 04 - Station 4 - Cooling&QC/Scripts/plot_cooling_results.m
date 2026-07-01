%% =========================================================
%% COOLING & DIAMETER QC STATION — Result Plotting
%% =========================================================
%% Generates publication-quality figures for the report.
%% Called automatically by run_cooling_simulation.m
%% =========================================================

fprintf('Generating plots...\n');
timestamp = datestr(now, 'yyyymmdd_HHMMSS');

%% --- Figure 1: Diameter Control Performance ---
figure('Name', 'Diameter Control', 'Position', [100 100 900 700]);

subplot(3,1,1);
plot(time, data.d_measured, 'b', 'LineWidth', 0.5); hold on;
plot(time, d_target * ones(size(time)), 'k--', 'LineWidth', 1.5);
plot(time, (d_target + d_warn) * ones(size(time)), 'r--', 'LineWidth', 1);
plot(time, (d_target - d_warn) * ones(size(time)), 'r--', 'LineWidth', 1);
xline(dist_time, 'm--', '5% Flow Step', 'LineWidth', 1.2, 'LabelOrientation', 'horizontal');
ylabel('Diameter (mm)');
title('Station 4 — Diameter Control with PID + Smith Predictor');
legend('Measured', 'Setpoint', '±0.05 mm Tolerance', '', 'Location', 'best');
grid on; xlim([0 t_final]);

subplot(3,1,2);
plot(time, data.v_pull_cmd, 'r', 'LineWidth', 1); hold on;
plot(time, data.v_pull_act, 'b', 'LineWidth', 0.8);
xline(dist_time, 'm--', 'LineWidth', 1.2);
ylabel('Puller Speed (m/min)');
legend('Command', 'Actual (motor lag)', 'Location', 'best');
grid on; xlim([0 t_final]);

subplot(3,1,3);
plot(time, data.error * 1000, 'b', 'LineWidth', 0.5); hold on;
yline(d_warn*1000, 'r--'); yline(-d_warn*1000, 'r--');
xline(dist_time, 'm--', 'LineWidth', 1.2);
ylabel('Error (μm)');
xlabel('Time (s)');
legend('Diameter Error', '±50 μm Tolerance', 'Location', 'best');
grid on; xlim([0 t_final]);

sgtitle(sprintf('Station 4 — %s Recipe — Diameter Control', recipe));
saveas(gcf, ['Fig_Diameter_Control', timestamp, '.png']);
fprintf('  Saved: Fig_Diameter_Control.png\n');

%% --- Figure 2: Water Bath Temperature ---
figure('Name', 'Water Bath', 'Position', [100 100 900 400]);

subplot(2,1,1);
plot(time, data.T_bath, 'b', 'LineWidth', 1); hold on;
yline(T_bath_SP, 'k--', 'Setpoint', 'LineWidth', 1.5);
yline(T_bath_SP + hyst_bath, 'r--', 'Fan ON');
yline(T_bath_SP - hyst_bath, 'g--', 'Fan OFF');
ylabel('Temperature (°C)');
title('Water Bath Temperature — ON/OFF Control');
grid on; xlim([0 t_final]);

subplot(2,1,2);
stairs(time, data.fan_state, 'r', 'LineWidth', 1.2);
ylabel('Cooling Fan');
xlabel('Time (s)');
yticks([0 1]); yticklabels({'OFF', 'ON'});
grid on; xlim([0 t_final]);

saveas(gcf, ['Fig_Bath_Temperature', timestamp, '.png']);
fprintf('  Saved: Fig_Bath_Temperature.png\n');

%% --- Figure 3: Disturbance Response Detail ---
figure('Name', 'Disturbance Detail', 'Position', [100 100 800 500]);

t_zoom_start = dist_time - 2;
t_zoom_end   = min(dist_time + 20, t_final);
idx_zoom = time >= t_zoom_start & time <= t_zoom_end;

subplot(2,1,1);
plot(time(idx_zoom), data.d_measured(idx_zoom), 'b', 'LineWidth', 1); hold on;
plot(time(idx_zoom), (d_target + d_target * data.d_actual(idx_zoom) / ...
    max(abs(data.d_actual(idx_zoom)+eps))*0) + data.d_actual(idx_zoom), ...
    'g--', 'LineWidth', 0.8);
yline(d_target, 'k--', 'LineWidth', 1.5);
yline(d_target + d_warn, 'r--'); yline(d_target - d_warn, 'r--');
xline(dist_time, 'm-', '+5% Flow', 'LineWidth', 2);
ylabel('Diameter (mm)');
title('Disturbance Response — Zoomed View');
legend('Measured (delayed)', 'Setpoint', 'Tolerance', '', 'Location', 'best');
grid on;

subplot(2,1,2);
plot(time(idx_zoom), data.v_pull_cmd(idx_zoom), 'r', 'LineWidth', 1.2); hold on;
yline(v_pull_nom, 'k--', 'Nominal');
xline(dist_time, 'm-', 'LineWidth', 2);
ylabel('Puller Speed (m/min)');
xlabel('Time (s)');
title('Controller Output — Puller Speed');
grid on;

saveas(gcf, ['Fig_Disturbance_Response', timestamp, '.png']);
fprintf('  Saved: Fig_Disturbance_Response.png\n');

%% --- Figure 4: Smith Predictor vs No Compensation ---
% Re-run with plain PID (no Smith Predictor) for comparison
fprintf('  Running plain PID comparison...\n');

data_plain = run_plain_pid_comparison(time, N_steps, params, ...
    noise_d, noise_bath, dist_time, d_target, T_bath_SP, hyst_bath, ...
    T_bath_init, v_pull_nom);

figure('Name', 'Smith vs Plain PID', 'Position', [100 100 800 500]);

subplot(2,1,1);
plot(time, data.d_measured, 'b', 'LineWidth', 1); hold on;
plot(time, data_plain.d_measured, 'r', 'LineWidth', 1);
yline(d_target, 'k--', 'LineWidth', 1.5);
yline(d_target + d_warn, 'k:', 'LineWidth', 1);
yline(d_target - d_warn, 'k:', 'LineWidth', 1);
xline(dist_time, 'm--', 'LineWidth', 1.2);
ylabel('Diameter (mm)');
title('Smith Predictor vs Plain PID — Diameter Response');
legend('PID + Smith Predictor', 'Plain PID (detuned)', 'Setpoint', 'Location', 'best');
grid on; xlim([0 t_final]);

subplot(2,1,2);
plot(time, data.v_pull_cmd, 'b', 'LineWidth', 1); hold on;
plot(time, data_plain.v_pull_cmd, 'r', 'LineWidth', 1);
yline(v_pull_nom, 'k--');
xline(dist_time, 'm--', 'LineWidth', 1.2);
ylabel('Puller Speed (m/min)');
xlabel('Time (s)');
legend('PID + Smith', 'Plain PID', 'Location', 'best');
grid on; xlim([0 t_final]);

saveas(gcf, ['Fig_Smith_vs_PlainPID', timestamp, '.png']);
fprintf('  Saved: Fig_Smith_vs_PlainPID.png\n');

fprintf('All plots generated.\n');