%% =========================================================
%% COOLING & DIAMETER QC STATION — Parameter Initialization
%% =========================================================
%% Loads all physical, controller, and recipe parameters for
%% the cooling bath, air drying, and diameter control simulation.
%% =========================================================

%% clear; clc;
fprintf('\n=== Cooling & Diameter QC Station — Parameter Init ===\n\n');

%% --- SIMULATION SETTINGS ---
Ts       = 0.05;          % s — sample time (50 ms)
t_final  = 3000;            % s — total simulation time
N_steps  = round(t_final / Ts);
time     = (0:N_steps-1)' * Ts;

%% --- RECIPE SELECTION ---
recipe = 'PLA';           % 'PLA' or 'PETG'

switch recipe
    case 'PLA'
        T_die       = 200;    % °C — die exit temperature
        T_bath_SP   = 30;     % °C — water bath setpoint
        Tg          = 60;     % °C — glass transition temperature
        rho_poly    = 1240;   % kg/m³
        Cp_poly     = 1800;   % J/(kg·°C)
        k_poly      = 0.13;   % W/(m·°C)
        B_swell     = 1.25;   % die swell ratio
    case 'PETG'
        T_die       = 235;
        T_bath_SP   = 40;
        Tg          = 80;
        rho_poly    = 1270;
        Cp_poly     = 1700;
        k_poly      = 0.15;
        B_swell     = 1.20;
end

fprintf('Recipe: %s\n', recipe);

%% --- DIE AND EXTRUSION PARAMETERS ---
d_die       = 2.0;            % mm — die orifice diameter
d_swell     = B_swell * d_die; % mm — swollen diameter after die exit
d_target    = 1.75;           % mm — target filament diameter
DR          = (d_swell / d_target)^2;  % draw ratio
v_ext       = 1.72;           % m/min — extrusion velocity (PLA nominal)
v_pull_nom  = DR * v_ext;     % m/min — nominal puller speed

fprintf('Die swell: %.2f mm,   Draw ratio: %.2f,   v_pull_nom: %.2f m/min\n', ...
    d_swell, DR, v_pull_nom);

%% --- DIAMETER PROCESS PLANT (FOPDT) ---
K_d     = -0.25;      % mm/(m/min) — process gain (negative: faster pull → thinner)
tau_d   = 0.8;         % s — process time constant
theta   = 10.74;         % s — transport dead time (nominal)
N_delay = round(theta / Ts);  % delay buffer length (samples)

fprintf('Plant: K = %.2f mm/(m/min),   tau = %.1f s,   theta = %.2f s,   N = %d samples\n', ...
    K_d, tau_d, theta, N_delay);

%% --- PULLER MOTOR ---
tau_motor = 0.1;       % s — motor time constant
v_pull_min = 0.5;      % m/min — minimum puller speed
v_pull_max = 7.0;      % m/min — maximum puller speed

%% --- PID CONTROLLER GAINS (DIC-401) ---
Kp_pid  = 4.0;        % (m/min)/mm
Ki_pid  = 5.0;         % (m/min)/(mm·s)
Kd_pid  = 0.8;         % (m/min)·s/mm
tau_f   = Ts;           % s — derivative filter time constant

%% --- SMITH PREDICTOR MODEL ---
K_model     = K_d;     % model gain (= plant gain for nominal case)
tau_model   = tau_d;    % model time constant (= plant for nominal)
theta_model = theta;    % model dead time (= plant for nominal)
N_model     = round(theta_model / Ts);

%% --- WATER BATH PARAMETERS ---
m_water     = 5.0;     % kg — water mass (5 liters)
Cp_water    = 4186;    % J/(kg·°C)
T_bath_init = T_bath_SP;  % °C — initial bath temperature
h_bath      = 15;      % W/(m²·°C) — bath surface convection
A_bath      = 0.1;     % m² — bath surface area
Q_filament  = 74;      % W — heat input from filament (steady state)
Q_cooling   = 100;     % W — cooling capacity (fan + radiator)
hyst_bath   = 2.0;     % °C — hysteresis band (±2°C)
T_ambient   = 25;      % °C

%% --- SENSOR NOISE ---
sigma_d     = 0.005;   % mm — diameter measurement noise (1σ)
sigma_bath  = 0.3;     % °C — bath temperature noise (1σ)
rng(42);               % fixed seed for reproducibility

%% --- ALARM THRESHOLDS ---
d_warn      = 0.05;    % mm — warning threshold (|d - SP|)
d_alarm     = 0.10;    % mm — alarm threshold (|d - SP|)
alarm_persistence = 3.0; % s — alarm must persist this long

%% --- DISTURBANCE SCENARIO ---
% 5% step in melt flow rate at t = 15 s
dist_time   = 15;      % s — time of disturbance
dist_mag    = 0.05;    % fractional flow increase (5%)
% Effect on diameter: d_new = d_old * sqrt(1 + dist_mag)
dist_d_effect = d_target * (sqrt(1 + dist_mag) - 1);  % mm

fprintf('Disturbance: +%.0f%% flow at t=%.0f s → +%.4f mm diameter effect\n', ...
    dist_mag*100, dist_time, dist_d_effect);

fprintf('\n=== Parameters loaded successfully ===\n');