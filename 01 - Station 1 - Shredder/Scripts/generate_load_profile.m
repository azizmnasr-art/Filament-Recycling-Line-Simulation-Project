function load_torque = generate_load_profile(t, scenario)
%% GENERATE_LOAD_PROFILE  Creates realistic shredding load profiles
%
%  INPUTS:
%    t        - Current simulation time (seconds)
%    scenario - Test scenario string:
%               'normal'        — steady shredding, no jams
%               'single_jam'    — one jam event at t=30s
%               'triple_jam'    — three persistent jams (causes lockout)
%               'variable_feed' — realistic varying load
%
%  OUTPUT:
%    load_torque — Normalized torque load (0–15, where 10 = rated)

    switch scenario
        case 'normal'
            % Steady load with minor variations
            load_torque = 5.5 + 1.0 * sin(0.5 * t) + 0.5 * sin(1.3 * t);

        case 'single_jam'
            % Normal load, then jam at t=30s lasting 8 seconds
            if t < 30
                load_torque = 5.5 + 0.5 * sin(0.5 * t);
            elseif t < 38
                load_torque = 12.0;    % Exceeds I_jam (10A)
            else
                load_torque = 5.5 + 0.5 * sin(0.5 * t);  % Jam cleared by reverse
            end

        case 'triple_jam'
            % Three jams that persist (cannot be cleared by reverse)
            base_load = 5.5 + 0.5 * sin(0.5 * t);
            jam_load = 12.0;

            if t >= 20 && t < 40
                load_torque = jam_load;   % 1st jam
            elseif t >= 47 && t < 65
                load_torque = jam_load;   % 2nd jam (after retry)
            elseif t >= 72 && t < 100
                load_torque = jam_load;   % 3rd jam → FAULT
            else
                load_torque = base_load;
            end

        case 'variable_feed'
            % Realistic: ramp up, fluctuate, occasional heavy load
            if t < 5
                load_torque = 2.0 + t * 0.7;  % Gradual start
            elseif t < 60
                load_torque = 3.5 + 2.0 * sin(0.3*t) + 1.5 * sin(0.7*t) ...
                             + 1.0 * sin(1.5*t);
            elseif t < 65
                load_torque = 7.0;  % Heavy load (near warning)
            else
                load_torque = 3.0 + 1.5 * sin(0.4*t);
            end

        otherwise
            load_torque = 5.5;
    end

    % Clamp to physical limits
    load_torque = max(0, min(15, load_torque));

end