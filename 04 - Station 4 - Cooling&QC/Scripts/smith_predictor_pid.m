function [v_pull_cmd, ctrl_state] = smith_predictor_pid( ...
    d_measured, SP, ctrl_state, params)
%% SMITH_PREDICTOR_PID  PID controller with Smith Predictor dead-time compensation.
%
%   Implements the discrete Smith Predictor algorithm:
%     1. Update delay-free internal model
%     2. Retrieve delayed model prediction from circular buffer
%     3. Compute corrected feedback (d_hat)
%     4. Run PID on corrected feedback
%     5. Apply anti-windup clamping
%
%   INPUTS:
%     d_measured  — laser micrometer measurement (mm, absolute)
%     SP          — diameter setpoint (mm, absolute)
%     ctrl_state  — struct containing controller state variables
%     params      — parameter struct
%
%   OUTPUTS:
%     v_pull_cmd  — puller speed command (m/min)
%     ctrl_state  — updated controller state

Ts = params.Ts;

% Convert measurement to deviation from target
d_meas_dev = d_measured - params.d_target;

%% Step 1: Update delay-free internal model
% First-order model: d_model' = (-d_model + K * delta_v) / tau
delta_v = ctrl_state.v_pull_prev - params.v_pull_nom;
ctrl_state.d_model = ctrl_state.d_model + (Ts / params.tau_model) * ...
    (-ctrl_state.d_model + params.K_model * delta_v);

%% Step 2: Get delayed model prediction from circular buffer
d_model_delayed = ctrl_state.delay_buffer(ctrl_state.buf_ptr);

%% Step 3: Store current model prediction in buffer, advance pointer
ctrl_state.delay_buffer(ctrl_state.buf_ptr) = ctrl_state.d_model;
ctrl_state.buf_ptr = mod(ctrl_state.buf_ptr, params.N_model) + 1;

%% Step 4: Compute Smith Predictor corrected feedback
% d_hat removes the dead time from the feedback signal
d_hat = d_meas_dev - d_model_delayed + ctrl_state.d_model;

%% Step 5: PID controller (positional form)
e = d_hat - (SP - params.d_target);   % error in deviation coordinates

% Proportional
P = params.Kp_pid * e;

% Integral (accumulated)
I_new = ctrl_state.I + params.Ki_pid * Ts * e;

% Derivative (on PV, filtered)
dPV = (d_hat - ctrl_state.d_hat_prev) / Ts;
alpha_f = Ts / (params.tau_f + Ts);
ctrl_state.D_filt = ctrl_state.D_filt + alpha_f * (dPV - ctrl_state.D_filt);
D = params.Kd_pid * ctrl_state.D_filt;   % negative: derivative on PV

% Raw output (bias + PID)
u_raw = params.v_pull_nom + P + I_new + D;

% Saturate
v_pull_cmd = max(params.v_pull_min, min(params.v_pull_max, u_raw));

% Anti-windup: freeze integral if saturated
if abs(v_pull_cmd - u_raw) < 1e-6
    ctrl_state.I = I_new;   % not saturated — update integral
end
% else: integral stays at previous value (clamping)

%% Update state for next iteration
ctrl_state.d_hat_prev = d_hat;
ctrl_state.v_pull_prev = v_pull_cmd;
ctrl_state.e_prev = e;
end