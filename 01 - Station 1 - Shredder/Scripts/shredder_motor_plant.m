function [current_out, current_noisy] = ...
    shredder_motor_plant(motor_cmd, speed_cmd, load_torque, ...
                         current_in, dt, noise)
%% SHREDDER_MOTOR_PLANT  Simulates motor current response to load
%
%  1st-order model: τ·dI/dt + I = K·(load_torque × motor_on)
%  Plus sensor noise for realism.

    %% Parameters
    tau_motor = 0.3;      % s — time constant
    K_motor = 1.0;        % gain
    I_idle = 2.0;         % A — no-load current

    %% Compute target current
    if motor_cmd > 0
        I_target = I_idle + K_motor * load_torque * abs(speed_cmd);
    else
        I_target = 0;     % Motor off → no current
    end

    %% First-order dynamics
    alpha = dt / (tau_motor + dt);   % Discrete approximation
    current_out = (1 - alpha) * current_in + alpha * I_target;

    %% Add sensor noise
    current_noisy = current_out + noise;
    current_noisy = max(0, current_noisy);  % Current cannot be negative

end