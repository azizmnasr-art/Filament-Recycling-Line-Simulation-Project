%% =========================================================
%% COOLING & DIAMETER QC STATION — Robustness Analysis Sweep
%% =========================================================
%% Sweeps the actual transport delay theta from 7.0 s to 15.0 s
%% while the Smith Predictor model remains fixed at 10.74 s.
%% Evaluates stability, standard deviation, peak error, and Cpk.
%% =========================================================

init_cooling_params;

% Override gains if running the Robust/Detuned tuning mode
% Set to true to run the robust tuning sweep, or false for nominal tuning
use_robust_tuning = true; 

if use_robust_tuning
    Kp_pid = 2.0;
    Ki_pid = 2.5;
    Kd_pid = 0.4;
    fprintf('Using ROBUST tuning (Kp=%.1f, Ki=%.1f, Kd=%.1f)\n', Kp_pid, Ki_pid, Kd_pid);
else
    fprintf('Using NOMINAL tuning (Kp=%.1f, Ki=%.1f, Kd=%.1f)\n', Kp_pid, Ki_pid, Kd_pid);
end

% Set Smith Predictor model parameters explicitly to nominal (10.74s)
theta_model = 10.74;
N_model     = round(theta_model / Ts);

params = struct( ...
    'Ts', Ts, 'K_d', K_d, 'tau_d', tau_d, 'theta', theta, ...
    'N_delay', N_delay, 'tau_motor', tau_motor, ...
    'v_pull_min', v_pull_min, 'v_pull_max', v_pull_max, ...
    'v_pull_nom', v_pull_nom, ...
    'K_model', K_d, 'tau_model', tau_d, ...
    'theta_model', theta_model, 'N_model', N_model, ...
    'Kp_pid', Kp_pid, 'Ki_pid', Ki_pid, 'Kd_pid', Kd_pid, ...
    'tau_f', tau_f, 'rho_poly', rho_poly, 'Cp_poly', Cp_poly, ...
    'd_target', d_target, 'T_die', T_die, ...
    'm_water', m_water, 'Cp_water', Cp_water, ...
    'h_bath', h_bath, 'A_bath', A_bath, ...
    'Q_filament', Q_filament, 'Q_cooling', Q_cooling, ...
    'T_ambient', T_ambient, 'dist_d_effect', dist_d_effect);

%% Sweep settings
theta_sweep = 7.0 : 0.5 : 15.0;
N_sweep     = length(theta_sweep);

% Pre-allocate results metrics
res_std      = zeros(N_sweep, 1);
res_max_err  = zeros(N_sweep, 1);
res_cpk      = zeros(N_sweep, 1);
res_peak_err = zeros(N_sweep, 1);
res_stable   = zeros(N_sweep, 1);

fprintf('\nStarting Robustness Sweep (7.0 s to 15.0 s)...\n');
fprintf('-----------------------------------------------------------\n');
fprintf(' %-10s | %-10s | %-10s | %-10s | %-8s\n', 'Delay (s)', 'Std Dev', 'Max Err', 'Cpk', 'Stable?');
fprintf('-----------------------------------------------------------\n');

for i = 1:N_sweep
    theta_act = theta_sweep(i);
    
    % Update plant parameters in the struct
    params.theta = theta_act;
    params.N_delay = round(theta_act / Ts);
    
    % Re-initialize simulation buffers & states
    plant_delay_buffer = zeros(params.N_delay, 1);
    plant_delay_ptr = 1;
    
    ctrl_state = struct();
    ctrl_state.d_model      = 0;
    ctrl_state.delay_buffer = zeros(params.N_model, 1);
    ctrl_state.buf_ptr      = 1;
    ctrl_state.I            = 0;
    ctrl_state.D_filt       = 0;
    ctrl_state.d_hat_prev   = 0;
    ctrl_state.v_pull_prev  = v_pull_nom;
    ctrl_state.e_prev       = 0;
    
    d_plant     = 0;
    v_motor     = v_pull_nom;
    T_bath_cur  = T_bath_init;
    cooling_fan = 0;
    
    % Generate local noise sequences (fixed seed per run for fair comparison)
    rng(42);
    noise_d    = sigma_d * randn(N_steps, 1);
    noise_bath = sigma_bath * randn(N_steps, 1);
    
    % Pre-allocate logging
    d_measured_abs = zeros(N_steps, 1);
    d_actual_dev   = zeros(N_steps, 1);
    v_pull_act     = zeros(N_steps, 1);
    error_log      = zeros(N_steps, 1);
    
    %% Simulation loop
    for k = 1:N_steps
        t = time(k);
        dist_active = (t >= dist_time);
        
        [d_plant, v_motor, T_bath_cur, ~] = sim_diameter_plant( ...
            ctrl_state.v_pull_prev, d_plant, v_motor, T_bath_cur, ...
            cooling_fan, dist_active, params);
            
        % Transport delay
        d_delayed = plant_delay_buffer(plant_delay_ptr);
        plant_delay_buffer(plant_delay_ptr) = d_plant;
        plant_delay_ptr = mod(plant_delay_ptr, params.N_delay) + 1;
        
        d_meas_abs = d_target + d_delayed + noise_d(k);
        
        % Simple bath ON/OFF (to prevent errors, keep fan updated)
        if T_bath_cur > T_bath_SP + hyst_bath
            cooling_fan = 1;
        elseif T_bath_cur < T_bath_SP - hyst_bath
            cooling_fan = 0;
        end
        
        % Smith Predictor + PID
        [v_cmd, ctrl_state] = smith_predictor_pid( ...
            d_meas_abs, d_target, ctrl_state, params);
            
        % Log
        d_measured_abs(k) = d_meas_abs;
        d_actual_dev(k)   = d_plant;
        v_pull_act(k)     = v_motor;
        error_log(k)      = d_meas_abs - d_target;
    end
    
    %% Metrics Calculation
    % Determine stability: check if the actual diameter is blowing up
    if max(abs(d_actual_dev(round(40/Ts):end))) > 0.5
        is_stable = 0;
        stable_str = 'NO';
    else
        is_stable = 1;
        stable_str = 'YES';
    end
    
    % Compute steady-state standard deviation & Cpk
    % We use a 10s steady-state window at the end: t in [50, 60] s
    ss_start = round(50 / Ts);
    ss_data = d_measured_abs(ss_start:end);
    
    std_val = std(ss_data);
    max_err_val = max(abs(ss_data - d_target));
    
    % Cpk calculation (using estimated sigma from R-bar of subgroups of size n=5)
    % Consistent with spc_analysis_cooling.m
    n_subgroup = 5;
    samples_per_sub = 20; % 1.0 second subgroups
    n_groups = floor(length(ss_data) / samples_per_sub);
    R_vals = zeros(n_groups, 1);
    Xbar_vals = zeros(n_groups, 1);
    for g = 1:n_groups
        sub_idx = (g-1)*samples_per_sub + 1 : (g-1)*samples_per_sub + n_subgroup;
        sub = ss_data(sub_idx);
        Xbar_vals(g) = mean(sub);
        R_vals(g) = max(sub) - min(sub);
    end
    R_bar = mean(R_vals);
    Xbar_bar = mean(Xbar_vals);
    d2 = 2.326;
    sigma_est = R_bar / d2;
    
    USL = d_target + d_warn; % 1.80
    LSL = d_target - d_warn; % 1.70
    Cpu = (USL - Xbar_bar) / (3 * sigma_est);
    Cpl = (Xbar_bar - LSL) / (3 * sigma_est);
    cpk_val = min(Cpu, Cpl);
    
    % Compute peak disturbance error (shifting analysis window by actual delay)
    % Disturbance injected at t=15s. Arrives at sensor at t=15+theta_act.
    % We evaluate the peak error in the window [15 + theta_act, 15 + theta_act + 8] s.
    t_arr = 15 + theta_act;
    idx_arr_start = round(t_arr / Ts);
    idx_arr_end = round((t_arr + 8) / Ts);
    
    if idx_arr_end <= N_steps
        peak_err_val = max(abs(error_log(idx_arr_start:idx_arr_end)));
    else
        peak_err_val = max(abs(error_log(idx_arr_start:end)));
    end
    
    % Save
    res_std(i)      = std_val;
    res_max_err(i)  = max_err_val;
    res_cpk(i)      = cpk_val;
    res_peak_err(i) = peak_err_val;
    res_stable(i)   = is_stable;
    
    fprintf(' %-10.2f | %-10.4f | %-10.4f | %-10.3f | %-8s\n', ...
        theta_act, std_val, max_err_val, cpk_val, stable_str);
end
fprintf('-----------------------------------------------------------\n');

%% --- Save data to workspace ---
save('robustness_results.mat', 'theta_sweep', 'res_std', 'res_max_err', 'res_cpk', 'res_peak_err', 'res_stable', 'use_robust_tuning');

%% --- Plotting ---
figure('Name', 'Robustness Analysis', 'Position', [150, 150, 800, 600]);

subplot(3,1,1);
plot(theta_sweep, res_cpk, 'b-o', 'LineWidth', 1.5, 'MarkerSize', 6); hold on;
yline(0.8, 'r--', 'Acceptability Limit (0.8)', 'LineWidth', 1.2);
yline(1.0, 'g--', 'Excellent Limit (1.0)', 'LineWidth', 1.2);
ylabel('Cpk Index');
title('Process Capability (Cpk) vs. Actual Transport Delay');
grid on; xlim([7.0, 15.0]);

subplot(3,1,2);
plot(theta_sweep, res_std * 1000, 'r-s', 'LineWidth', 1.5, 'MarkerSize', 6);
ylabel('Std Dev (\mum)');
title('Steady-State Diameter Standard Deviation vs. Actual Transport Delay');
grid on; xlim([7.0, 15.0]);

subplot(3,1,3);
plot(theta_sweep, res_peak_err * 1000, 'm-d', 'LineWidth', 1.5, 'MarkerSize', 6); hold on;
yline(d_warn * 1000, 'r--', 'Tolerance (\pm50 \mum)', 'LineWidth', 1.2);
ylabel('Peak Error (\mum)');
xlabel('Actual Transport Delay \theta (s)');
title('Post-Disturbance Peak Error vs. Actual Transport Delay');
grid on; xlim([7.0, 15.0]);

if use_robust_tuning
    sgtitle('Station 4 — Robustness Analysis (ROBUST TUNING)');
    saveas(gcf, 'Fig_Robustness_Analysis_Robust.png');
else
    sgtitle('Station 4 — Robustness Analysis (NOMINAL TUNING)');
    saveas(gcf, 'Fig_Robustness_Analysis_Nominal.png');
end
fprintf('\nSaved Robustness Analysis plots!\n');
