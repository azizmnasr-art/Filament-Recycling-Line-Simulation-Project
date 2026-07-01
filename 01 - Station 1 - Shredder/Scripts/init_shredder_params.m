%% =========================================================
%% SHREDDER STATION — Parameter Initialization
%% Station 1: Shredding & Grinding
%% =========================================================
%% Run this script before opening the Simulink model
%% =========================================================

%%clear; clc;
fprintf('=== Shredder Station Parameters ===\n\n');

%% --- MOTOR PARAMETERS ---
I_rated = 10;              % A — rated motor current
I_idle = 0.20 * I_rated;   % A — no-load current (20% of rated)
I_normal = 0.55 * I_rated; % A — typical shredding current
I_warn = 0.80 * I_rated;   % A — warning threshold (80%)
I_jam = 1.00 * I_rated;    % A — jam detection threshold (100%)

fprintf('Motor current thresholds:\n');
fprintf('  Idle:    %.1f A (%.0f%%)\n', I_idle, I_idle/I_rated*100);
fprintf('  Normal:  %.1f A (%.0f%%)\n', I_normal, I_normal/I_rated*100);
fprintf('  Warning: %.1f A (%.0f%%)\n', I_warn, I_warn/I_rated*100);
fprintf('  Jam:     %.1f A (%.0f%%)\n\n', I_jam, I_jam/I_rated*100);

%% --- MOTOR DYNAMICS ---
tau_motor = 0.3;            % s — motor current response time constant
K_motor = 1.0;              % Gain (normalized)

%% --- VFD SPEED SETTINGS ---
speed_forward = 1.0;        % Normalized (1.0 = 100% forward speed)
speed_reverse = -0.6;       % Reverse at 60% (negative = reverse)
speed_slow = 0.5;           % Reduced speed (reserved for soft-start)

%% --- JAM DETECTION & RECOVERY TIMING ---
t_jam_confirm = 2.0;        % s — current > threshold for this long = jam
t_reverse_pulse = 3.0;      % s — reverse rotation duration
t_retry_wait = 1.0;         % s — pause between reverse and retry
max_retries = 3;             % Max consecutive retries before fault lockout

fprintf('Jam recovery parameters:\n');
fprintf('  Confirmation time:  %.1f s\n', t_jam_confirm);
fprintf('  Reverse duration:   %.1f s\n', t_reverse_pulse);
fprintf('  Retry wait:         %.1f s\n', t_retry_wait);
fprintf('  Max retries:        %d\n\n', max_retries);

%% --- HOPPER LEVEL PARAMETERS ---
hopper_capacity = 100;      % units — maximum hopper capacity
hopper_initial = 50;        % units — initial level for simulation
feed_rate = 10;             % units/s — material input rate
shred_rate = 8;             % units/s — material output rate (at full speed)
hopper_high = 80;           % units — stop infeed above this level
hopper_low = 20;            % units — warning below this level

%% --- SENSOR NOISE ---
noise_amplitude = 0.25;      % A — current sensor noise (std deviation)
noise_seed = 42;             % Random seed for reproducibility

%% --- SIMULATION SETTINGS ---
Ts = 0.01;                  % s — simulation sample time (10 ms)
T_sim = 120;                % s — total simulation time (2 minutes)

%% --- PACK PARAMETERS INTO STRUCT (for MATLAB Function block) ---
params.I_rated = I_rated;
params.I_idle = I_idle;
params.I_normal = I_normal;
params.I_warn = I_warn;
params.I_jam = I_jam;
params.tau_motor = tau_motor;
params.K_motor = K_motor;
params.speed_forward = speed_forward;
params.speed_reverse = speed_reverse;
params.speed_slow = speed_slow;
params.t_jam_confirm = t_jam_confirm;
params.t_reverse_pulse = t_reverse_pulse;
params.t_retry_wait = t_retry_wait;
params.max_retries = max_retries;
params.hopper_capacity = hopper_capacity;
params.hopper_high = hopper_high;
params.hopper_low = hopper_low;
params.feed_rate = feed_rate;
params.shred_rate = shred_rate;
params.noise_amplitude = noise_amplitude;

fprintf('=== Parameters loaded successfully ===\n');
fprintf('Run simulation time: %.0f seconds\n', T_sim);