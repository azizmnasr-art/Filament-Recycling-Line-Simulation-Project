%% =========================================================
%% EXTRUDER STATION — Anti-Windup Comparison
%% =========================================================
%% Demonstrates the effect of clamping anti-windup by running
%% Zone 2 preheat WITH and WITHOUT anti-windup enabled.
%% =========================================================

clear; clc; close all;

%% --- Parameters (Zone 2 only) ---
m = 1.2; Cp = 500; Q_max = 400; h = 10; A = 0.025;
T_amb = 25; SP = 190;
Kp = 2.0; Ki = 0.005; Kd = 50; Ts = 0.5; tau_f = 5.0;

T_sim = 1200;  t = 0:Ts:T_sim;  N = length(t);

%% --- Run both cases ---
for mode = 1:2  % 1 = with AW, 2 = without AW
    T = T_amb;
    I_acc = 0; PV_prev = T_amb; D_filt = 0;
    T_log = zeros(N,1);  u_log = zeros(N,1);  I_log = zeros(N,1);

    for k = 1:N
        e = SP - T;
        P = Kp * e;
        I_acc = I_acc + Ki * Ts * e;
        dPV = (T - PV_prev) / Ts;
        alpha = Ts / (tau_f + Ts);
        D_filt = (1-alpha)*D_filt + alpha*(-Kd*dPV);
        u_raw = P + I_acc + D_filt;
        u = max(0, min(1, u_raw));

        % Anti-windup (only in mode 1)
        if mode == 1 && u_raw ~= u
            I_acc = I_acc - Ki * Ts * e;  % Undo the integral update
        end

        % Plant dynamics (single zone, no coupling)
        Q_in = Q_max * u;
        Q_loss = h * A * (T - T_amb);
        dT = (Q_in - Q_loss) / (m * Cp);
        T = T + dT * Ts;

        PV_prev = T;
        T_log(k) = T;  u_log(k) = u;  I_log(k) = I_acc;
        
    end

    if mode == 1
        T_aw = T_log; u_aw = u_log; I_aw = I_log;
        
    else
        T_no = T_log; u_no = u_log; I_no = I_log;
    end
end

%% --- Plot ---
figure('Name', 'Anti-Windup Comparison', ...
    'Position', [100, 100, 1000, 700], 'Color', 'w');

subplot(3,1,1);
plot(t, T_aw, 'b-', 'LineWidth', 2); hold on;
plot(t, T_no, 'r--', 'LineWidth', 2); hold on;
plot(t, SP, 'g-', 'LineWidth', 1);
yline(SP, 'k--', 'Setpoint', 'LineWidth', 1.5);
ylabel('Temperature (°C)');
title('Zone 2 Preheat: With vs Without Anti-Windup', 'FontSize', 14);
legend('With Anti-Windup', 'Without Anti-Windup', 'Location', 'southeast');
grid on; xlim([0 T_sim]);

% Annotate overshoot
[pk_no, idx_no] = max(T_no);
overshoot_no = pk_no - SP;
text(t(idx_no), pk_no + 3, sprintf('Overshoot: %.1f°C!', overshoot_no), ...
    'Color', 'r', 'FontWeight', 'bold', 'FontSize', 11);

subplot(3,1,2);
plot(t, u_aw*100, 'b-', 'LineWidth', 1.5); hold on;
plot(t, u_no*100, 'r--', 'LineWidth', 1.5);
ylabel('Duty Cycle (%)');
title('Controller Output');
legend('With AW', 'Without AW'); grid on; xlim([0 T_sim]);

subplot(3,1,3);
plot(t, I_aw, 'b-', 'LineWidth', 1.5); hold on;
plot(t, I_no, 'r--', 'LineWidth', 1.5);
ylabel('Integral Accumulator');
xlabel('Time (s)');
title('Integral Term — Windup Visible in Red Curve');
legend('With AW (bounded)', 'Without AW (unbounded)');
grid on; xlim([0 T_sim]);

saveas(gcf, 'extruder_anti_windup_comparison.png');
fprintf('Figure saved: extruder_anti_windup_comparison.png\n');
fprintf('Overshoot WITHOUT anti-windup: %.1f°C\n', overshoot_no);
fprintf('Overshoot WITH anti-windup:    %.1f°C\n', max(T_aw) - SP);