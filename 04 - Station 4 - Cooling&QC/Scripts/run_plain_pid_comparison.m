function data_plain = run_plain_pid_comparison(time, N_steps, params, ...
    noise_d, noise_bath, dist_time, d_target, T_bath_SP, hyst_bath, ...
    T_bath_init, v_pull_nom)
%% RUN_PLAIN_PID_COMPARISON  Run simulation with plain PID (no Smith Predictor).
%  Used to generate the comparison plot showing why Smith Predictor is needed.
%  The plain PID is detuned by 60% (Kp, Ki, Kd reduced) for stability.

Ts = params.Ts;
N_delay = params.N_delay;

% Detuned PID gains (60% reduction for stability with dead time)
Kp_plain = params.Kp_pid * 0.4;   % 1.6 instead of 4.0
Ki_plain = params.Ki_pid * 0.4;   % 2.0 instead of 5.0
Kd_plain = params.Kd_pid * 0.4;   % 0.32 instead of 0.8

% Pre-allocate
data_plain.d_measured = zeros(N_steps, 1);
data_plain.v_pull_cmd = zeros(N_steps, 1);

% State
d_plant = 0; v_motor = v_pull_nom;
T_bath_cur = T_bath_init; cooling_fan = 0;
I_acc = 0; d_prev_filt = 0; D_filt = 0;
v_cmd_prev = v_pull_nom;

plant_delay_buffer = zeros(N_delay, 1);
plant_delay_ptr = 1;

for k = 1:N_steps
    t = time(k);
    dist_active = (t >= dist_time);

    % Plant
    [d_plant, v_motor, T_bath_cur, ~] = sim_diameter_plant( ...
        v_cmd_prev, d_plant, v_motor, T_bath_cur, ...
        cooling_fan, dist_active, params);

    % Transport delay
    d_delayed = plant_delay_buffer(plant_delay_ptr);
    plant_delay_buffer(plant_delay_ptr) = d_plant;
    plant_delay_ptr = mod(plant_delay_ptr, N_delay) + 1;

    % Measurement
    d_meas = d_target + d_delayed + noise_d(k);

    % Bath ON/OFF
    T_meas = T_bath_cur + noise_bath(k);
    if T_meas > T_bath_SP + hyst_bath, cooling_fan = 1;
    elseif T_meas < T_bath_SP - hyst_bath, cooling_fan = 0; end

    % Plain PID (NO Smith Predictor — uses raw delayed measurement)
    e = (d_meas - d_target);  % error in deviation
    P = Kp_plain * e;
    I_acc = I_acc + Ki_plain * Ts * e;

    dPV = ((d_meas - d_target) - d_prev_filt) / Ts;
    alpha_f = Ts / (params.tau_f + Ts);
    D_filt = D_filt + alpha_f * (dPV - D_filt);
    D = Kd_plain * D_filt;

    u_raw = v_pull_nom + P + I_acc + D;
    v_cmd = max(params.v_pull_min, min(params.v_pull_max, u_raw));
    if abs(v_cmd - u_raw) > 1e-6, I_acc = I_acc - Ki_plain * Ts * e; end

    d_prev_filt = d_meas - d_target;
    v_cmd_prev = v_cmd;

    data_plain.d_measured(k) = d_meas;
    data_plain.v_pull_cmd(k) = v_cmd;
end
end