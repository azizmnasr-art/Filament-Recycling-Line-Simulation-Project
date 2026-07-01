%% =========================================================
%% COOLING & DIAMETER QC STATION — Main Simulation
%% =========================================================
%% Runs the complete Station 4 simulation including:
%%   - Diameter control with PID + Smith Predictor
%%   - Water bath ON/OFF temperature control
%%   - Flow disturbance injection
%%   - Measurement noise
%%   - Data logging for analysis
%% =========================================================

%% Initialize parameters
init_cooling_params;

%% Pack parameters into struct for function passing
params = struct( ...
    'Ts', Ts, 'K_d', K_d, 'tau_d', tau_d, 'theta', theta, ...
    'N_delay', N_delay, 'tau_motor', tau_motor, ...
    'v_pull_min', v_pull_min, 'v_pull_max', v_pull_max, ...
    'v_pull_nom', v_pull_nom, ...
    'K_model', K_model, 'tau_model', tau_model, ...
    'theta_model', theta_model, 'N_model', N_model, ...
    'Kp_pid', Kp_pid, 'Ki_pid', Ki_pid, 'Kd_pid', Kd_pid, ...
    'tau_f', tau_f, 'rho_poly', rho_poly, 'Cp_poly', Cp_poly, ...
    'd_target', d_target, 'T_die', T_die, ...
    'm_water', m_water, 'Cp_water', Cp_water, ...
    'h_bath', h_bath, 'A_bath', A_bath, ...
    'Q_filament', Q_filament, 'Q_cooling', Q_cooling, ...
    'T_ambient', T_ambient, 'dist_d_effect', dist_d_effect);

%% Pre-allocate data storage
data.d_actual    = zeros(N_steps, 1);   % true diameter deviation (before delay)
data.d_measured  = zeros(N_steps, 1);   % measured diameter (absolute, with noise + delay)
data.d_hat       = zeros(N_steps, 1);   % Smith Predictor corrected feedback
data.v_pull_cmd  = zeros(N_steps, 1);   % puller speed command
data.v_pull_act  = zeros(N_steps, 1);   % actual puller speed (after motor lag)
data.T_bath      = zeros(N_steps, 1);   % water bath temperature
data.T_filament  = zeros(N_steps, 1);   % filament exit temperature
data.error       = zeros(N_steps, 1);   % diameter error
data.fan_state   = zeros(N_steps, 1);   % cooling fan ON/OFF
data.warning     = zeros(N_steps, 1);   % warning flag
data.alarm       = zeros(N_steps, 1);   % alarm flag

%% Initialize plant delay buffer (transport delay from plant to sensor)
plant_delay_buffer = zeros(N_delay, 1);
plant_delay_ptr = 1;

%% Initialize controller state
ctrl_state = struct();
ctrl_state.d_model     = 0;                     % internal model state
ctrl_state.delay_buffer = zeros(N_model, 1);     % Smith Predictor delay buffer
ctrl_state.buf_ptr     = 1;                      % circular buffer pointer
ctrl_state.I           = 0;                      % integral accumulator
ctrl_state.D_filt      = 0;                      % filtered derivative
ctrl_state.d_hat_prev  = 0;                      % previous corrected feedback
ctrl_state.v_pull_prev = v_pull_nom;             % previous puller command
ctrl_state.e_prev      = 0;                      % previous error

%% Initialize plant state
d_plant     = 0;           % diameter deviation (mm)
v_motor     = v_pull_nom;  % motor speed (m/min)
T_bath_cur  = T_bath_init; % bath temperature (°C)
cooling_fan = 0;           % fan state

%% Generate noise sequences
noise_d    = sigma_d * randn(N_steps, 1);
noise_bath = sigma_bath * randn(N_steps, 1);

%% ========== MAIN SIMULATION LOOP ==========
fprintf('\n--- Starting simulation (%d steps, %.1f s) ---\n', N_steps, t_final);

for k = 1:N_steps
    t = time(k);

    %% --- Determine disturbance state ---
    dist_active = (t >= dist_time);

    %% --- Plant simulation (one step) ---
    [d_plant, v_motor, T_bath_cur, T_fil] = sim_diameter_plant( ...
        ctrl_state.v_pull_prev, d_plant, v_motor, T_bath_cur, ...
        cooling_fan, dist_active, params);

    %% --- Transport delay (plant → sensor) ---
    % Store current diameter in delay buffer, read delayed value
    d_delayed = plant_delay_buffer(plant_delay_ptr);
    plant_delay_buffer(plant_delay_ptr) = d_plant;
    plant_delay_ptr = mod(plant_delay_ptr, N_delay) + 1;

    %% --- Sensor measurement (delayed + noise) ---
    d_measured_abs = d_target + d_delayed + noise_d(k);

    %% --- Water bath ON/OFF control (TIC-401) ---
    T_bath_meas = T_bath_cur + noise_bath(k);
    if T_bath_meas > T_bath_SP + hyst_bath
        cooling_fan = 1;
    elseif T_bath_meas < T_bath_SP - hyst_bath
        cooling_fan = 0;
    end

    %% --- Diameter PID + Smith Predictor (DIC-401) ---
    [v_cmd, ctrl_state] = smith_predictor_pid( ...
        d_measured_abs, d_target, ctrl_state, params);

    %% --- Alarm logic ---
    d_error = abs(d_measured_abs - d_target);
    warning_flag = d_error > d_warn;
    alarm_flag   = d_error > d_alarm;

    %% --- Log data ---
    data.d_actual(k)    = d_plant;
    data.d_measured(k)  = d_measured_abs;
    data.v_pull_cmd(k)  = v_cmd;
    data.v_pull_act(k)  = v_motor;
    data.T_bath(k)      = T_bath_cur;
    data.T_filament(k)  = T_fil;
    data.error(k)       = d_measured_abs - d_target;
    data.fan_state(k)   = cooling_fan;
    data.warning(k)     = warning_flag;
    data.alarm(k)       = alarm_flag;
end

fprintf('--- Simulation complete ---\n\n');

%% ========== RESULTS SUMMARY ==========
% Steady-state analysis (last 10 seconds)
ss_start = round((t_final - 10) / Ts);
d_ss = data.d_measured(ss_start:end);
fprintf('=== PERFORMANCE SUMMARY ===\n');
fprintf('Steady-state mean diameter: %.4f mm (target: %.2f mm)\n', mean(d_ss), d_target);
fprintf('Steady-state std deviation: %.4f mm\n', std(d_ss));
fprintf('Steady-state max |error|:   %.4f mm\n', max(abs(d_ss - d_target)));
fprintf('Within ±0.05 mm: %.1f%%\n', 100*sum(abs(d_ss-d_target)<0.05)/length(d_ss));

% Peak error after disturbance
dist_idx = round(dist_time / Ts);
post_dist = data.error(dist_idx:min(dist_idx+round(15/Ts), N_steps));
fprintf('\nPost-disturbance peak |error|: %.4f mm\n', max(abs(post_dist)));
fprintf('Recovery to ±0.02 mm: ');
recovery_idx = find(abs(post_dist) < 0.02, 1, 'first');
if ~isempty(recovery_idx)
    fprintf('%.2f s after disturbance\n', recovery_idx * Ts);
else
    fprintf('NOT achieved in window\n');
end

%% ========== CALL PLOTTING SCRIPT ==========
plot_cooling_results;