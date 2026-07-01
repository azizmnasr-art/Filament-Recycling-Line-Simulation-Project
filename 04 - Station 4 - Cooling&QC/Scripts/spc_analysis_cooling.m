%% =========================================================
%% COOLING & DIAMETER QC STATION — SPC Analysis
%% =========================================================
%% Computes X-bar and R control charts, Cp, Cpk from simulation data.
%% Run AFTER run_cooling_simulation.m has completed.
%% =========================================================

fprintf('\n=== SPC Analysis — Diameter Quality ===\n\n');

%% --- Configuration ---
n_subgroup = 5;          % measurements per subgroup
subgroup_interval = 1.0; % seconds between subgroups
samples_per_subgroup = round(subgroup_interval / Ts);

% Use only RUNNING state data (after initial transient + post-disturbance)
% Analyze last 30 seconds of simulation as "steady production"
spc_start_time = 30;     % s
spc_start_idx = round(spc_start_time / Ts);
spc_data = data.d_measured(spc_start_idx:end);

%% --- Form subgroups ---
n_samples = length(spc_data);
n_groups = floor(n_samples / samples_per_subgroup);
fprintf('SPC data: %.1f s of production → %d subgroups (n=%d each)\n', ...
    (n_samples * Ts), n_groups, n_subgroup);

Xbar = zeros(n_groups, 1);
R    = zeros(n_groups, 1);

for i = 1:n_groups
    start = (i-1) * samples_per_subgroup + 1;
    % Take first n_subgroup samples from each interval
    idx = start : min(start + n_subgroup - 1, n_samples);
    subgroup = spc_data(idx);
    Xbar(i) = mean(subgroup);
    R(i) = max(subgroup) - min(subgroup);
end

%% --- Control chart constants (for n=5) ---
A2 = 0.577;    % X-bar chart factor
D3 = 0;        % R chart lower factor
D4 = 2.114;    % R chart upper factor
d2 = 2.326;    % Bias correction factor

%% --- Compute chart limits ---
Xbar_bar = mean(Xbar);    % grand mean
R_bar    = mean(R);        % average range

UCL_Xbar = Xbar_bar + A2 * R_bar;
LCL_Xbar = Xbar_bar - A2 * R_bar;

UCL_R = D4 * R_bar;
LCL_R = D3 * R_bar;   % = 0 for n < 7

%% --- Process capability ---
USL = d_target + d_warn;   % 1.80 mm
LSL = d_target - d_warn;   % 1.70 mm
sigma_est = R_bar / d2;    % estimated process standard deviation

Cp  = (USL - LSL) / (6 * sigma_est);
Cpu = (USL - Xbar_bar) / (3 * sigma_est);
Cpl = (Xbar_bar - LSL) / (3 * sigma_est);
Cpk = min(Cpu, Cpl);

fprintf('\n--- Control Chart Parameters ---\n');
fprintf('Grand Mean (X-bar-bar): %.4f mm\n', Xbar_bar);
fprintf('Average Range (R-bar):  %.4f mm\n', R_bar);
fprintf('Sigma estimate:         %.4f mm\n', sigma_est);
fprintf('\nX-bar Chart: UCL=%.4f  CL=%.4f  LCL=%.4f\n', UCL_Xbar, Xbar_bar, LCL_Xbar);
fprintf('R Chart:     UCL=%.4f  CL=%.4f  LCL=%.4f\n', UCL_R, R_bar, LCL_R);

fprintf('\n--- Process Capability ---\n');
fprintf('USL = %.2f mm   LSL = %.2f mm\n', USL, LSL);
fprintf('Cp  = %.3f', Cp);
if Cp >= 1.0, fprintf('  ✓ CAPABLE\n'); else, fprintf('  ✗ NOT CAPABLE\n'); end
fprintf('Cpk = %.3f', Cpk);
if Cpk >= 0.8, fprintf('  ✓ ACCEPTABLE\n'); else, fprintf('  ✗ BELOW TARGET\n'); end
fprintf('Cpu = %.3f   Cpl = %.3f\n', Cpu, Cpl);

%% --- Western Electric Rules Check ---
fprintf('\n--- Western Electric Rules ---\n');
sigma_xbar = R_bar / (d2 * sqrt(n_subgroup));
violations = 0;

% Rule 1: One point beyond 3σ
rule1 = Xbar > Xbar_bar + 3*sigma_xbar | Xbar < Xbar_bar - 3*sigma_xbar;
fprintf('Rule 1 (1 pt > 3σ):  %d violations\n', sum(rule1));
violations = violations + sum(rule1);

% Rule 2: 2 of 3 consecutive beyond 2σ
rule2_count = 0;
for i = 3:n_groups
    pts = abs(Xbar(i-2:i) - Xbar_bar) > 2*sigma_xbar;
    if sum(pts) >= 2, rule2_count = rule2_count + 1; end
end
fprintf('Rule 2 (2/3 > 2σ):  %d violations\n', rule2_count);
violations = violations + rule2_count;

% Rule 3: 4 of 5 consecutive beyond 1σ
rule3_count = 0;
for i = 5:n_groups
    pts = abs(Xbar(i-4:i) - Xbar_bar) > sigma_xbar;
    if sum(pts) >= 4, rule3_count = rule3_count + 1; end
end
fprintf('Rule 3 (4/5 > 1σ):  %d violations\n', rule3_count);
violations = violations + rule3_count;

% Rule 4: 8 consecutive on one side
rule4_count = 0;
for i = 8:n_groups
    pts = Xbar(i-7:i) - Xbar_bar;
    if all(pts > 0) || all(pts < 0), rule4_count = rule4_count + 1; end
end
fprintf('Rule 4 (8 same side): %d violations\n', rule4_count);
violations = violations + rule4_count;

if violations == 0
    fprintf('\n★ Process is IN CONTROL — no Western Electric rule violations.\n');
else
    fprintf('\n⚠ Process has %d total violations — investigate assignable causes.\n', violations);
end

%% --- Plot X-bar and R Charts ---
figure('Name', 'SPC Charts', 'Position', [100 100 900 600]);
subgroup_num = 1:n_groups;

subplot(2,1,1);
plot(subgroup_num, Xbar, 'b.-', 'LineWidth', 1, 'MarkerSize', 8); hold on;
yline(Xbar_bar, 'g-', 'CL', 'LineWidth', 1.5);
yline(UCL_Xbar, 'r--', 'UCL', 'LineWidth', 1.2);
yline(LCL_Xbar, 'r--', 'LCL', 'LineWidth', 1.2);
yline(d_target, 'k:', 'Target', 'LineWidth', 1);
ylabel('X-bar (mm)');
title(sprintf('X-bar Chart (n=%d)  |  Cp=%.2f  Cpk=%.2f', n_subgroup, Cp, Cpk));
grid on;

% Highlight out-of-control points
ooc = Xbar > UCL_Xbar | Xbar < LCL_Xbar;
if any(ooc)
    plot(subgroup_num(ooc), Xbar(ooc), 'ro', 'MarkerSize', 10, 'LineWidth', 2);
end

subplot(2,1,2);
plot(subgroup_num, R, 'b.-', 'LineWidth', 1, 'MarkerSize', 8); hold on;
yline(R_bar, 'g-', 'CL', 'LineWidth', 1.5);
yline(UCL_R, 'r--', 'UCL', 'LineWidth', 1.2);
yline(LCL_R, 'r--', 'LCL', 'LineWidth', 1.2);
ylabel('Range R (mm)');
xlabel('Subgroup Number');
title('R Chart');
grid on;

sgtitle(sprintf('Station 4 — SPC Control Charts — %s', recipe));
saveas(gcf, 'Fig_SPC_Charts.png');
fprintf('\nSaved: Fig_SPC_Charts.png\n');

%% --- Histogram + Normal Fit ---
figure('Name', 'Diameter Distribution', 'Position', [100 100 600 400]);
histogram(spc_data, 50, 'Normalization', 'pdf', 'FaceColor', [0.3 0.6 0.9]); hold on;
x_fit = linspace(min(spc_data), max(spc_data), 200);
y_fit = normpdf(x_fit, mean(spc_data), std(spc_data));
plot(x_fit, y_fit, 'r-', 'LineWidth', 2);
xline(USL, 'r--', 'USL', 'LineWidth', 1.5);
xline(LSL, 'r--', 'LSL', 'LineWidth', 1.5);
xline(d_target, 'k-', 'Target', 'LineWidth', 1.5);
xlabel('Diameter (mm)');
ylabel('Probability Density');
title(sprintf('Diameter Distribution — μ=%.4f mm, σ=%.4f mm', mean(spc_data), std(spc_data)));
grid on;
saveas(gcf, 'Fig_Diameter_Histogram.png');
fprintf('Saved: Fig_Diameter_Histogram.png\n');