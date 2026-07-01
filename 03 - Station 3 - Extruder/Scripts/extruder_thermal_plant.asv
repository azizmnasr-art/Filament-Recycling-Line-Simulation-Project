function T_new = extruder_thermal_plant(T, u, Q_visc, params)
%% EXTRUDER_THERMAL_PLANT  4-zone coupled thermal dynamics (one timestep)
%
%  Implements the coupled energy balance ODE system from Section 2.2
%  using forward Euler integration.
%
%  INPUTS:
%    T      - [4×1] current zone temperatures (°C)
%    u      - [4×1] SSR duty cycles (0–1)
%    Q_visc - [4×1] viscous dissipation heat per zone (W)
%    params - parameter struct from init_extruder_params
%
%  OUTPUTS:
%    T_new  - [4×1] updated zone temperatures after one Ts step

Ts = params.Ts;
T_amb = params.T_ambient;
Cp = params.Cp_steel;
k_c = params.k_coupling;

T_new = zeros(4, 1);

for i = 1:4
    % --- Heater input ---
    Q_heater = params.Q_max(i) * u(i);

    % --- Convection loss to ambient ---
    Q_conv = params.h_conv * params.A_surf(i) * (T(i) - T_amb);

    % --- Conduction to neighboring zones ---
    Q_cond = 0;
    if i > 1   % Left neighbor exists
        Q_cond = Q_cond + k_c * (T(i) - T(i-1));
    end
    if i < 4   % Right neighbor exists
        Q_cond = Q_cond + k_c * (T(i) - T(i+1));
    end

    % --- Energy balance: m·Cp·dT/dt = Q_in - Q_out ---
    dTdt = (Q_heater - Q_conv - Q_cond + Q_visc(i)) / ...
        (params.m(i) * Cp);

    % --- Forward Euler integration ---
    T_new(i) = T(i) + dTdt * Ts;

    % --- Physical constraint: cannot go below ambient ---
    T_new(i) = max(T_amb, T_new(i));
end

end