function [d_actual, v_pull_actual, T_bath, T_filament] = ...
    sim_diameter_plant_feedforward(v_pull_cmd, d_prev, v_motor_prev, ...
    T_bath_prev, cooling_fan, flow_frac_actual, params)
%% SIM_DIAMETER_PLANT_FEEDFORWARD  Station 4 plant with variable flow input.
%
%   This variant preserves the original Station 4 plant structure but accepts
%   a continuous fractional melt-flow disturbance instead of a binary flag.
%   A value of 0.05 represents a 5% increase in volumetric melt flow.

Ts = params.Ts;

%% Puller motor dynamics
alpha_m = Ts / (params.tau_motor + Ts);
v_pull_actual = v_motor_prev + alpha_m * (v_pull_cmd - v_motor_prev);
v_pull_actual = max(params.v_pull_min, ...
    min(params.v_pull_max, v_pull_actual));

%% Diameter dynamics
delta_v = v_pull_actual - params.v_pull_nom;

% Mass-conservation relationship: d is proportional to sqrt(flow).
flow_ratio = max(1 + flow_frac_actual, eps);
d_disturbance = params.d_target * (sqrt(flow_ratio) - 1);

d_actual = d_prev + (Ts / params.tau_d) * ...
    (-d_prev + params.K_d * delta_v + d_disturbance);

%% Water-bath thermal dynamics
Q_loss = params.h_bath * params.A_bath * ...
    (T_bath_prev - params.T_ambient);
Q_cool = params.Q_cooling * cooling_fan;

dT_bath = (params.Q_filament - Q_loss - Q_cool) / ...
    (params.m_water * params.Cp_water);
T_bath = T_bath_prev + dT_bath * Ts;

%% Informational filament-exit temperature
tau_cool = (params.rho_poly * params.Cp_poly * ...
    params.d_target * 1e-3) / (4 * 800);
t_residence = 0.5 / (params.v_pull_nom / 60);
T_filament = T_bath_prev + (params.T_die - T_bath_prev) * ...
    exp(-t_residence / tau_cool);
end
