function [u, I_out, D_filt_out, e] = extruder_pid( ...
    SP, PV, I_prev, PV_prev, D_filt_prev, ...
    Kp, Ki, Kd, Ts, tau_f, u_min, u_max)
%% EXTRUDER_PID  Discrete PID with derivative-on-PV and clamping anti-windup
%
%  Implements a single-zone PID temperature controller as specified in
%  Sections 5.3 and 6.1 of the Extruder Simulation Document.
%
%  INPUTS:
%    SP          - Setpoint temperature (°C)
%    PV          - Process variable: measured zone temperature (°C)
%    I_prev      - Previous integral accumulator value
%    PV_prev     - Previous PV value (for derivative on PV)
%    D_filt_prev - Previous filtered derivative value
%    Kp, Ki, Kd  - PID gains
%    Ts          - Sample time (s)
%    tau_f       - Derivative filter time constant (s)
%    u_min       - Output lower saturation limit (0)
%    u_max       - Output upper saturation limit (1)
%
%  OUTPUTS:
%    u           - Controller output (SSR duty cycle, 0–1)
%    I_out       - Updated integral accumulator
%    D_filt_out  - Updated filtered derivative
%    e           - Current error (SP - PV)

%% --- Error ---
e = SP - PV;

%% --- Proportional term ---
P = Kp * e;

%% --- Integral term (tentative update) ---
I_tentative = I_prev + Ki * Ts * e;

%% --- Derivative term (on PV, filtered) ---
% Derivative acts on PV (not error) to avoid setpoint kick
dPV = (PV - PV_prev) / Ts;

% First-order low-pass filter on derivative
alpha = Ts / (tau_f + Ts);
D_filt = (1 - alpha) * D_filt_prev + alpha * (-Kd * dPV);
% Negative sign: if PV is rising, derivative should reduce output

%% --- Raw PID output ---
u_raw = P + I_tentative + D_filt;

%% --- Saturation (SSR clamp) ---
u = max(u_min, min(u_max, u_raw));

%% --- Anti-windup: clamping method ---
% If output is saturated, freeze the integral (do not update)
if u_raw ~= u
    % Output was clipped — integral windup would occur
    I_out = I_prev;       % Freeze integral at previous value
else
    % Output is in linear range — allow integral to update
    I_out = I_tentative;
end

%% --- Store filtered derivative for next call ---
D_filt_out = D_filt;

end