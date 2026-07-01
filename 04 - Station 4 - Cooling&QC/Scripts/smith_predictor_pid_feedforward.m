function [v_pull_cmd, ctrl_state, terms] = ...
    smith_predictor_pid_feedforward(d_measured, SP, flow_frac_est, ...
    ctrl_state, params)
%% SMITH_PREDICTOR_PID_FEEDFORWARD  Feedforward + Smith-PID controller.
%
%   The estimated melt-flow disturbance is used in two places:
%     1. Inverse-model feedforward adjusts puller speed immediately.
%     2. The Smith internal model receives the same disturbance estimate so
%        the feedback loop does not incorrectly oppose the feedforward action.

Ts = params.Ts;
flow_ratio_est = max(1 + flow_frac_est, eps);

% Estimated diameter disturbance from the measured/estimated flow change.
d_dist_est = params.d_target * (sqrt(flow_ratio_est) - 1);

% Linear inverse of the simulated diameter plant.
delta_v_ff = -d_dist_est / params.K_model;

%% Update the delay-free two-input internal model
delta_v_model = ctrl_state.v_pull_prev - params.v_pull_nom;
ctrl_state.d_model = ctrl_state.d_model + ...
    (Ts / params.tau_model) * (-ctrl_state.d_model + ...
    params.K_model * delta_v_model + d_dist_est);

%% Retrieve and update delayed model prediction
d_model_delayed = ctrl_state.delay_buffer(ctrl_state.buf_ptr);
ctrl_state.delay_buffer(ctrl_state.buf_ptr) = ctrl_state.d_model;
ctrl_state.buf_ptr = mod(ctrl_state.buf_ptr, params.N_model) + 1;

%% Smith-corrected feedback
d_meas_dev = d_measured - params.d_target;
d_hat = d_meas_dev - d_model_delayed + ctrl_state.d_model;
e = d_hat - (SP - params.d_target);

%% PID residual-feedback correction
P = params.Kp_pid * e;
I_new = ctrl_state.I + params.Ki_pid * Ts * e;

dPV = (d_hat - ctrl_state.d_hat_prev) / Ts;
alpha_f = Ts / (params.tau_f + Ts);
ctrl_state.D_filt = ctrl_state.D_filt + ...
    alpha_f * (dPV - ctrl_state.D_filt);
D = params.Kd_pid * ctrl_state.D_filt;

delta_v_fb = P + I_new + D;
u_raw = params.v_pull_nom + delta_v_ff + delta_v_fb;
v_pull_cmd = max(params.v_pull_min, min(params.v_pull_max, u_raw));

% Clamp the feedback integrator when the total command is saturated.
if abs(v_pull_cmd - u_raw) < 1e-6
    ctrl_state.I = I_new;
end

ctrl_state.d_hat_prev = d_hat;
ctrl_state.v_pull_prev = v_pull_cmd;
ctrl_state.e_prev = e;

terms = struct('d_hat', d_hat, 'd_dist_est', d_dist_est, ...
    'delta_v_ff', delta_v_ff, 'delta_v_fb', delta_v_fb, ...
    'u_raw', u_raw);
end
