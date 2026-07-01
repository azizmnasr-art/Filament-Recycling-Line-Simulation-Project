%% =========================================================
%% WASH/DRY STATION — Parameter Initialization
%% Station 2: Washing & Drying
%% =========================================================
%% Run this script before opening the Simulink model
%% =========================================================
function wash_dry_params = func_init_wash_dry_params(recipe)
    fprintf('=== Wash/Dry Station Parameters ===\n\n');

    %% --- WASHING PHASE PARAMETERS ---
    C_initial = 1.0;         % Normalized contamination level (1.0 = dirty)
    C_target = 0.05;         % Target: 95% contamination removed
    k_wash = 0.02;           % Wash rate constant (1/s) at full agitation
    agitation_speed = 1.0;   % Normalized agitation speed (0–1)

% Wash timing
    t_wash_min = 120;        % s — minimum wash time (2 minutes)
    t_wash_max = 600;        % s — maximum wash time (10 minutes) — safety timeout

    fprintf('Washing parameters:\n');
    fprintf('  Initial contamination: %.2f\n', C_initial);
    fprintf('  Target contamination:  %.2f (%.0f%% removal)\n', C_target, (1-C_target)*100);
    fprintf('  Wash rate constant:    %.3f 1/s\n', k_wash);
    fprintf('  Time to 95%% clean:    %.0f s\n', -log(C_target/C_initial)/(k_wash*agitation_speed));
    fprintf('  Min wash time:         %.0f s\n', t_wash_min);
    fprintf('  Max wash time:         %.0f s\n\n', t_wash_max);

    %% --- TANK PARAMETERS ---
    tank_volume = 10;        % L — wash tank capacity
    fill_rate = 0.5;         % L/s — water fill rate
    drain_rate = 0.3;        % L/s — gravity drain rate
    t_fill = tank_volume / fill_rate;     % s — fill time
    t_drain = tank_volume / drain_rate;   % s — drain time
    
        fprintf('Tank parameters:\n');
        fprintf('  Volume:     %.0f L\n', tank_volume);
        fprintf('  Fill time:  %.1f s\n', t_fill);
        fprintf('  Drain time: %.1f s\n\n', t_drain);

    %% --- DRYING PHASE: THERMAL MODEL ---
    m_dryer = 0.8;           % kg — dryer chamber thermal mass
    Cp_dryer = 450;          % J/(kg·°C) — specific heat capacity
    Q_dryer_max = 500;       % W — heater element power
    h_dryer = 12;            % W/(m²·°C) — forced convection coefficient
    A_dryer = 0.03;          % m² — effective heat loss surface area
    T_ambient = 25;          % °C — ambient temperature
    
    % Derived thermal parameters
    tau_dryer = m_dryer * Cp_dryer / (h_dryer * A_dryer);
    K_dryer = Q_dryer_max / (h_dryer * A_dryer);
    
    fprintf('Dryer thermal model:\n');
    fprintf('  Time constant (τ):     %.0f s (%.1f min)\n', tau_dryer, tau_dryer/60);
    fprintf('  Steady-state gain (K): %.0f °C\n', K_dryer);
    fprintf('  Max temp (at 100%%):    %.0f °C (theoretical)\n\n', T_ambient + K_dryer);
    
    %% --- DRYING PHASE: MOISTURE MODEL ---
    M_initial = 0.15;        % Initial moisture content (15% after draining)
    M_target_PLA = 0.001;    % Target moisture for PLA: < 0.1%
    M_target_PETG = 0.0002;  % Target moisture for PETG: < 0.02%
    k_dry = 5e-4;            % Drying rate constant (1/(s·°C))
    
    % Calculate drying times at setpoint temperature
    T_SP_PLA = 60;           % °C — PLA drying temperature
    T_SP_PETG = 65;          % °C — PETG drying temperature
    dT_PLA = T_SP_PLA - T_ambient;
    dT_PETG = T_SP_PETG - T_ambient;
    
    t_dry_PLA = -log(M_target_PLA / M_initial) / (k_dry * dT_PLA);
    t_dry_PETG = -log(M_target_PETG / M_initial) / (k_dry * dT_PETG);
    
    fprintf('Moisture removal model:\n');
    fprintf('  Initial moisture: %.1f%%\n', M_initial*100);
    fprintf('  PLA target:       %.2f%% → drying time at %d°C: %.0f s (%.1f min)\n', ...
        M_target_PLA*100, T_SP_PLA, t_dry_PLA, t_dry_PLA/60);
    fprintf('  PETG target:      %.3f%% → drying time at %d°C: %.0f s (%.1f min)\n\n', ...
        M_target_PETG*100, T_SP_PETG, t_dry_PETG, t_dry_PETG/60);
    
    %% --- ON/OFF CONTROLLER PARAMETERS ---
    T_dryer_SP_PLA = 60;     % °C — PLA drying setpoint
    T_dryer_SP_PETG = 65;    % °C — PETG drying setpoint
    T_hysteresis = 3;        % °C — deadband half-width (±3°C)
    
    fprintf('ON/OFF controller:\n');
    fprintf('  PLA setpoint:  %d°C ± %d°C → range [%d, %d]°C\n', ...
        T_dryer_SP_PLA, T_hysteresis, T_dryer_SP_PLA-T_hysteresis, T_dryer_SP_PLA+T_hysteresis);
    fprintf('  PETG setpoint: %d°C ± %d°C → range [%d, %d]°C\n\n', ...
        T_dryer_SP_PETG, T_hysteresis, T_dryer_SP_PETG-T_hysteresis, T_dryer_SP_PETG+T_hysteresis);
    
    %% --- BATCH TIMING ---
    t_dry_min = 300;         % s — minimum drying time (5 min)
    t_dry_max = 900;         % s — maximum drying time (15 min) — safety timeout
    t_transfer = 10;         % s — material transfer time (gate open duration)
    
    %% --- SENSOR PARAMETERS ---
    moisture_noise = 0.005;  % Sensor noise amplitude (±0.5% moisture)
    temp_noise = 0.5;        % °C — temperature sensor noise
    moisture_sample_time = 5; % s — moisture sensor measurement interval
    
    %% --- SIMULATION SETTINGS ---
    Ts = 0.1;                % s — simulation sample time (100 ms)
    T_sim = 800;             % s — total simulation time (~13 minutes)
    
    %% --- RECIPE SELECTION ---
    % Set active recipe (change this to switch between PLA and PETG)
    if nargin < 1 || isempty(recipe)
        recipe = 'PLA';
    end
    switch recipe
        case 'PLA'
            T_dryer_SP = T_dryer_SP_PLA;
            M_target = M_target_PLA;
            fprintf('Active recipe: PLA (SP = %d°C, moisture target = %.2f%%)\n', T_dryer_SP, M_target*100);
        case 'PETG'
            T_dryer_SP = T_dryer_SP_PETG;
            M_target = M_target_PETG;
            fprintf('Active recipe: PETG (SP = %d°C, moisture target = %.3f%%)\n', T_dryer_SP, M_target*100);
    end
    
    %% --- PACK PARAMETERS INTO STRUCT ---
    wash_dry_params.C_initial = C_initial;
    wash_dry_params.C_target = C_target;
    wash_dry_params.k_wash = k_wash;
    wash_dry_params.agitation_speed = agitation_speed;
    wash_dry_params.t_wash_min = t_wash_min;
    wash_dry_params.t_wash_max = t_wash_max;
    wash_dry_params.tank_volume = tank_volume;
    wash_dry_params.fill_rate = fill_rate;
    wash_dry_params.drain_rate = drain_rate;
    wash_dry_params.t_fill = t_fill;
    wash_dry_params.t_drain = t_drain;
    wash_dry_params.m_dryer = m_dryer;
    wash_dry_params.Cp_dryer = Cp_dryer;
    wash_dry_params.Q_dryer_max = Q_dryer_max;
    wash_dry_params.h_dryer = h_dryer;
    wash_dry_params.A_dryer = A_dryer;
    wash_dry_params.T_ambient = T_ambient;
    wash_dry_params.tau_dryer = tau_dryer;
    wash_dry_params.K_dryer = K_dryer;
    wash_dry_params.M_initial = M_initial;
    wash_dry_params.M_target = M_target;
    wash_dry_params.k_dry = k_dry;
    wash_dry_params.T_dryer_SP = T_dryer_SP;
    wash_dry_params.T_hysteresis = T_hysteresis;
    wash_dry_params.t_dry_min = t_dry_min;
    wash_dry_params.t_dry_max = t_dry_max;
    wash_dry_params.t_transfer = t_transfer;
    wash_dry_params.moisture_noise = moisture_noise;
    wash_dry_params.temp_noise = temp_noise;
    
    fprintf('\n=== Parameters loaded successfully ===\n');
    fprintf('Simulation time: %.0f seconds (%.1f minutes)\n', T_sim, T_sim/60);
end