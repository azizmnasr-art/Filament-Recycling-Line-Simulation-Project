%% =========================================================
%% EXTRUDER STATION — Parameter Initialization
%% =========================================================
%% Loads all physical, controller, and recipe parameters for
%% the 4-zone thermally coupled extruder simulation.
%% =========================================================

%% clear; clc;
fprintf('\n=== Extruder Station Parameter Initialization ===\n\n');

%% --- PHYSICAL CONSTANTS ---
Cp_steel = 500;          % J/(kg·°C) — specific heat of carbon steel
T_ambient = 25;          % °C — ambient temperature
k_steel = 50;            % W/(m·°C) — thermal conductivity of steel

%% --- BARREL ZONE PROPERTIES ---
%           Zone1(Feed) Zone2(Comp) Zone3(Meter) Zone4(Die)
m       = [1.0,         1.2,        1.2,         0.8      ];  % kg
Q_max   = [300,         400,        400,         250      ];  % W
A_surf  = [0.02,        0.025,      0.025,       0.015    ];  % m²
h_conv  = 10;            % W/(m²·°C) — convection coefficient (all zones)

%% --- INTER-ZONE COUPLING ---
A_cross = 5e-4;          % m² — barrel cross-section area
L_zone  = 0.05;          % m  — center-to-center distance
k_coupling = 0.2;  % W/°C = 0.2
fprintf('Coupling coefficient: %.2f W/°C\n', k_coupling);

%% --- DERIVED THERMAL PARAMETERS ---
tau = m .* Cp_steel ./ (h_conv .* A_surf);   % Time constants (s)
K_gain = Q_max ./ (h_conv .* A_surf);        % Steady-state gains (°C)

fprintf('Time constants (s):     [%.0f, %.0f, %.0f, %.0f]\n', tau);
fprintf('Time constants (min):   [%.1f, %.1f, %.1f, %.1f]\n', tau/60);
fprintf('Steady-state gains (°C):[%.0f, %.0f, %.0f, %.0f]\n', K_gain);

%% --- VISCOUS DISSIPATION ---
screw_speed_nominal = 100;                   % RPM
Q_visc_nominal = [8, 25, 15, 5];            % W at nominal RPM
% Q_visc scales with (RPM / RPM_nominal)^2

%% --- RECIPE SETPOINTS ---
SP_PLA  = [150, 190, 210, 200];              % °C per zone
SP_PETG = [160, 230, 245, 235];              % °C per zone

%% --- PID CONTROLLER GAINS ---
%              Zone1   Zone2   Zone3   Zone4
Kp         = [0.1136,    0.1136,    0.1136,    0.1136   ];
Ki         = [0.01,      0.00215,    0.00215,    0.0215   ];
Kd         = [0.433,     0.433,     0.433,     0.433    ];
Ts         = 0.5;     % s — sample time (all zones)
tau_f      = 5.0;     % s — derivative filter time constant
u_min      = 0;       % SSR lower limit
u_max      = 1;       % SSR upper limit

%% --- SENSOR PARAMETERS ---
temp_noise_std = 1.0;  % °C — thermocouple noise (1σ)
tau_sensor = 2.0;      % s — thermocouple time constant

%% --- SIMULATION SETTINGS ---
T_sim = 2400;          % s — total simulation time (40 minutes)
t = 0:Ts:T_sim;
N = length(t);

%% --- STARTUP SFC PARAMETERS ---
soak_duration = 120;       % s — soak time after preheat
preheat_band  = 5;         % °C — zone must be within ±5°C of SP
preheat_hold_time = 60;    % s — must stay within band for this long
screw_ramp_rate = 10;      % RPM/s

%% --- SELECT ACTIVE RECIPE ---
recipe = 'PLA';
SP = SP_PLA;
screw_speed = screw_speed_nominal;

%% --- PACK INTO STRUCT ---
params.Cp_steel = Cp_steel;
params.T_ambient = T_ambient;
params.m = m;
params.Q_max = Q_max;
params.A_surf = A_surf;
params.h_conv = h_conv;
params.k_coupling = k_coupling;
params.tau = tau;
params.K_gain = K_gain;
params.Q_visc_nominal = Q_visc_nominal;
params.screw_speed_nominal = screw_speed_nominal;
params.SP_PLA = SP_PLA;
params.SP_PETG = SP_PETG;
params.Kp = Kp;
params.Ki = Ki;
params.Kd = Kd;
params.Ts = Ts;
params.tau_f = tau_f;
params.u_min = u_min;
params.u_max = u_max;
params.temp_noise_std = temp_noise_std;
params.tau_sensor = tau_sensor;
params.soak_duration = soak_duration;
params.preheat_band = preheat_band;
params.preheat_hold_time = preheat_hold_time;

fprintf('\n=== Parameters loaded successfully ===\n');
fprintf('Recipe: %s | SP = [%d, %d, %d, %d]°C\n', recipe, SP);
fprintf('Simulation time: %.0f s (%.1f min)\n', T_sim, T_sim/60);