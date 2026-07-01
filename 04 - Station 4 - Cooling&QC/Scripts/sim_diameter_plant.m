function [d_actual, v_pull_actual, T_bath, T_filament] = sim_diameter_plant( ...
    v_pull_cmd, d_prev, v_motor_prev, T_bath_prev, cooling_fan, ...
    dist_active, params)
%% SIM_DIAMETER_PLANT  Simulate one time step of the cooling station plant.
%
%   Models:
%     1. Puller motor dynamics (1st-order lag)
%     2. Diameter process (draw-down + dead time, via external buffer)
%     3. Water bath thermal dynamics (energy balance)
%     4. Filament cooling (for visualization only)
%
%   INPUTS:
%     v_pull_cmd   — commanded puller speed (m/min)
%     d_prev       — previous diameter state (mm, deviation from d_target)
%     v_motor_prev — previous motor speed (m/min)
%     T_bath_prev  — previous bath temperature (°C)
%     cooling_fan  — fan state (0 or 1)
%     dist_active  — disturbance active flag (0 or 1)
%     params       — parameter struct
%
%   OUTPUTS:
%     d_actual       — new diameter deviation (mm, before delay)
%     v_pull_actual  — actual motor speed after lag (m/min)
%     T_bath         — new bath temperature (°C)
%     T_filament     — filament temperature at bath exit (°C, for info)

Ts = params.Ts;

%% 1. Puller motor dynamics (first-order lag)
alpha_m = Ts / (params.tau_motor + Ts);
v_pull_actual = v_motor_prev + alpha_m * (v_pull_cmd - v_motor_prev);
v_pull_actual = max(params.v_pull_min, min(params.v_pull_max, v_pull_actual));

%% 2. Diameter process dynamics
% Input is deviation of puller speed from nominal
delta_v = v_pull_actual - params.v_pull_nom;

% Add disturbance as equivalent diameter offset
d_disturbance = 0;
if dist_active
    d_disturbance = params.dist_d_effect;
end

% First-order dynamics: d' = (-d + K * delta_v) / tau + disturbance/tau
% Euler integration:
d_actual = d_prev + (Ts / params.tau_d) * ...
    (-d_prev + params.K_d * delta_v + d_disturbance);

%% 3. Water bath thermal dynamics
% Energy balance: m*Cp*dT/dt = Q_filament - Q_loss - Q_cooling*fan
Q_loss = params.h_bath * params.A_bath * (T_bath_prev - params.T_ambient);
Q_cool = params.Q_cooling * cooling_fan;

dT_bath = (params.Q_filament - Q_loss - Q_cool) / ...
    (params.m_water * params.Cp_water);
T_bath = T_bath_prev + dT_bath * Ts;

%% 4. Filament exit temperature (informational)
tau_cool = (params.rho_poly * params.Cp_poly * params.d_target*1e-3) / ...
    (4 * 800);  % h_water = 800
t_residence = 0.5 / (params.v_pull_nom / 60);  % bath length / speed
T_filament = T_bath_prev + (params.T_die - T_bath_prev) * exp(-t_residence / tau_cool);
end