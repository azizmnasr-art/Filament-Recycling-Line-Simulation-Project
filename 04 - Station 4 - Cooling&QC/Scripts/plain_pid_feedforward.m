function [v_pull_cmd, ctrl_state, terms] = plain_pid_feedforward( ...
    d_measured, SP, flow_frac_est, ctrl_state, params)
%% PLAIN_PID_FEEDFORWARD  Delayed-measurement PID with optional feedforward.
%
%   This controller intentionally has no Smith Predictor. It is used only
%   for an architecture comparison against the Smith-compensated loop.

Ts = params.Ts;
flow_ratio_est = max(1 + flow_frac_est, eps);
d_dist_est = params.d_target * (sqrt(flow_ratio_est) - 1);
delta_v_ff = -d_dist_est / params.K_model;

% Positive diameter error requires a positive puller-speed correction
% because the diameter plant gain is negative.
e = d_measured - SP;
P = params.Kp_pid * e;
I_new = ctrl_state.I + params.Ki_pid * Ts * e;

dPV = (d_measured - ctrl_state.d_measured_prev) / Ts;
alpha_f = Ts / (params.tau_f + Ts);
ctrl_state.D_filt = ctrl_state.D_filt + ...
    alpha_f * (dPV - ctrl_state.D_filt);
D = params.Kd_pid * ctrl_state.D_filt;

delta_v_fb = P + I_new + D;
u_raw = params.v_pull_nom + delta_v_ff + delta_v_fb;
v_pull_cmd = max(params.v_pull_min, min(params.v_pull_max, u_raw));

if abs(v_pull_cmd - u_raw) < 1e-6
    ctrl_state.I = I_new;
end

ctrl_state.d_measured_prev = d_measured;
ctrl_state.v_pull_prev = v_pull_cmd;

terms = struct('d_hat', d_measured - params.d_target, ...
    'd_dist_est', d_dist_est, 'delta_v_ff', delta_v_ff, ...
    'delta_v_fb', delta_v_fb, 'u_raw', u_raw);
end
