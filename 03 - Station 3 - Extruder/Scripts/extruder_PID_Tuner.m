% Example: Verify Zone 2 gains
G2 = tf(1600, [2400 1]);           % Zone 2 plant transfer function
C2 = pid(2.0, 0.005, 50, 5.0);    % PID with derivative filter τ_f = 5 s

% Open PID Tuner
pidTuner(G2, C2)

% Or use automated tuning and compare
C2_auto = pidtune(G2, 'pidf');
fprintf('Manual:  Kp=%.3f  Ki=%.4f  Kd=%.1f\n', C2.Kp, C2.Ki, C2.Kd);
fprintf('Auto:    Kp=%.3f  Ki=%.4f  Kd=%.1f\n', C2_auto.Kp, C2_auto.Ki, C2_auto.Kd);

% Step response comparison
figure;
step(feedback(C2*G2, 1), feedback(C2_auto*G2, 1), 3000);
legend('Manual Tuning', 'MATLAB Auto-Tune');
title('Zone 2 — PID Step Response Comparison');