function [state_out, T_dryer_out, moisture_out, contamination_out, ...
          timer_out, heater_state_out, ...
          fill_valve, drain_valve, agitator, heater_cmd, blower, ...
          transfer_gate, batch_complete, alarm] = ...
    wash_dry_fsm(state_in, T_dryer_in, moisture_in, contamination_in, ...
                 timer_in, heater_state_in, ...
                 batch_start, extruder_request, dt)
%% WASH_DRY_FSM  Batch State Machine for Wash/Dry Station
%
%  This function implements the complete batch sequential control logic
%  for the washing and drying station. It is called at each simulation
%  timestep and manages:
%    - Batch phase sequencing (fill → wash → drain → dry → ready → release)
%    - Contamination decay during washing
%    - Dryer temperature dynamics with ON/OFF hysteresis control
%    - Moisture removal dynamics during drying
%    - Moisture threshold gate for quality assurance
%
%  INPUTS:
%    state_in        - Current batch state (integer 0–6)
%    T_dryer_in      - Current dryer temperature (°C)
%    moisture_in     - Current moisture content (fractional, 0–1)
%    contamination_in- Current contamination level (fractional, 0–1)
%    timer_in        - Current phase timer (seconds)
%    heater_state_in - Previous heater state (0/1) for hysteresis memory
%    batch_start     - Batch start command (boolean)
%    extruder_request- Extruder material request (boolean)
%    dt              - Simulation timestep (seconds)
%
%  OUTPUTS:
%    state_out       - Next batch state (integer 0–6)
%    T_dryer_out     - Updated dryer temperature (°C)
%    moisture_out    - Updated moisture content
%    contamination_out - Updated contamination level
%    timer_out       - Updated phase timer
%    heater_state_out- Current heater state (for hysteresis memory)
%    fill_valve      - Fill valve command (DO-202): 0=closed, 1=open
%    drain_valve     - Drain valve command (DO-203): 0=closed, 1=open
%    agitator        - Agitator motor command (DO-201): 0=off, 1=on
%    heater_cmd      - Heater enable command (DO-204): 0=off, 1=on
%    blower          - Blower fan command (DO-205): 0=off, 1=on
%    transfer_gate   - Transfer gate command (DO-206): 0=closed, 1=open
%    batch_complete  - Batch complete indicator (DO-207): 0/1
%    alarm           - Alarm level: 0=none, 1=warning, 2=fault

    %% --- STATE DEFINITIONS ---
    EMPTY     = 0;
    FILLING   = 1;
    WASHING   = 2;
    DRAINING  = 3;
    DRYING    = 4;
    READY     = 5;
    RELEASING = 6;

    %% --- PROCESS PARAMETERS ---
    % Washing
    C_initial       = 1.0;
    C_target        = 0.05;
    k_wash          = 0.02;
    agitation_speed = 1.0;
    t_wash_min      = 120;
    t_wash_max      = 600;

    % Tank
    t_fill  = 20;       % s (tank_volume / fill_rate = 10/0.5)
    t_drain = 33.3;     % s (tank_volume / drain_rate = 10/0.3)

    % Dryer thermal model
    m_dryer     = 0.8;
    Cp_dryer    = 450;
    Q_max       = 500;
    h_dryer     = 12;
    A_dryer     = 0.03;
    T_ambient   = 25;

    % Moisture
    M_initial   = 0.15;
    
    global active_moisture_target;
    if ~isempty(active_moisture_target)
        M_target = active_moisture_target;
    else
        M_target    = 0.001;    % PLA default
    end
    k_dry       = 5e-4;

    % ON/OFF controller
    global active_dryer_temp;
    if ~isempty(active_dryer_temp)
        T_setpoint = active_dryer_temp;
    else
        T_setpoint  = 60;       % °C (PLA default)
    end
    T_hyst      = 3;        % °C deadband half-width

    % Batch timing
    t_dry_min   = 300;
    t_dry_max   = 900;
    t_transfer  = 10;

    %% --- INITIALIZE OUTPUTS ---
    state         = state_in;
    T_dryer       = T_dryer_in;
    moisture      = moisture_in;
    contamination = contamination_in;
    timer         = timer_in;
    heater_state  = heater_state_in;

    fill_valve     = 0;
    drain_valve    = 0;
    agitator       = 0;
    heater_cmd     = 0;
    blower         = 0;
    transfer_gate  = 0;
    batch_complete = 0;
    alarm          = 0;

    %% --- STATE MACHINE LOGIC ---
    switch state

        case EMPTY  % ==============================================
            timer = 0;
            heater_state = 0;

            % Dryer cools passively when idle
            Q_loss = h_dryer * A_dryer * (T_dryer - T_ambient);
            dT = -Q_loss / (m_dryer * Cp_dryer);
            T_dryer = T_dryer + dT * dt;
            T_dryer = max(T_ambient, T_dryer);

            % Transition: start new batch
            if batch_start
                state = FILLING;
                timer = 0;
                contamination = C_initial;
                moisture = M_initial;
            end

        case FILLING  % ============================================
            fill_valve = 1;     % Open fill valve
            timer = timer + dt;

            % Dryer continues passive cooling during fill
            Q_loss = h_dryer * A_dryer * (T_dryer - T_ambient);
            dT = -Q_loss / (m_dryer * Cp_dryer);
            T_dryer = T_dryer + dT * dt;
            T_dryer = max(T_ambient, T_dryer);

            % Transition: tank full
            if timer >= t_fill
                state = WASHING;
                timer = 0;
            end

        case WASHING  % =============================================
            agitator = 1;       % Agitator ON
            timer = timer + dt;

            % Dryer continues passive cooling during wash
            Q_loss = h_dryer * A_dryer * (T_dryer - T_ambient);
            dT = -Q_loss / (m_dryer * Cp_dryer);
            T_dryer = T_dryer + dT * dt;
            T_dryer = max(T_ambient, T_dryer);

            % Contamination decay during washing
            contamination = contamination * exp(-k_wash * agitation_speed * dt);

            % Transition: clean enough AND minimum time met
            if contamination <= C_target && timer >= t_wash_min
                state = DRAINING;
                timer = 0;
            end

            % Safety timeout
            if timer >= t_wash_max
                state = DRAINING;
                timer = 0;
                alarm = 1;  % Warning: contamination target not reached
            end

        case DRAINING  % ============================================
            drain_valve = 1;    % Drain valve OPEN
            timer = timer + dt;

            % Dryer continues passive cooling during drain
            Q_loss = h_dryer * A_dryer * (T_dryer - T_ambient);
            dT = -Q_loss / (m_dryer * Cp_dryer);
            T_dryer = T_dryer + dT * dt;
            T_dryer = max(T_ambient, T_dryer);

            % Transition: tank drained
            if timer >= t_drain
                state = DRYING;
                timer = 0;
            end

        case DRYING  % ==============================================
            blower = 1;         % Blower ON (always during drying)
            timer = timer + dt;

            % --- ON/OFF Heater Control with Hysteresis ---
            if T_dryer < (T_setpoint - T_hyst)
                heater_state = 1;       % Too cold → turn ON
            elseif T_dryer > (T_setpoint + T_hyst)
                heater_state = 0;       % Too hot → turn OFF
            end
            % else: maintain previous state (hysteresis deadband)

            heater_cmd = heater_state;

            % --- Dryer Temperature Dynamics ---
            Q_in = Q_max * heater_cmd;
            Q_loss = h_dryer * A_dryer * (T_dryer - T_ambient);
            dT = (Q_in - Q_loss) / (m_dryer * Cp_dryer);
            T_dryer = T_dryer + dT * dt;

            % --- Moisture Removal Dynamics ---
            % Moisture decays faster at higher temperatures
            dM = -k_dry * (T_dryer - T_ambient) * moisture;
            %moisture = max(0, moisture + dM * dt);
            moisture = moisture + dM *dt;

            % --- Transition: dry enough AND minimum time ---
            if moisture <= M_target && timer >= t_dry_min
                state = READY;
                timer = 0;
                heater_state = 0;
            end

            % Safety timeout
            % if timer >= t_dry_max
            %     state = READY;
            %     timer = 0;
            %     heater_state = 0;
            %     if moisture > M_target
            %         alarm = 1;  % Warning: moisture not at target
            %     end
            % end

            % Warning: approaching timeout
            if timer >= (t_dry_max * 0.9) && moisture > M_target
                alarm = 1;
            end

        case READY  % ===============================================
            batch_complete = 1;
            timer = timer + dt;

            % Dryer cools passively while waiting
            Q_loss = h_dryer * A_dryer * (T_dryer - T_ambient);
            dT = -Q_loss / (m_dryer * Cp_dryer);
            T_dryer = T_dryer + dT * dt;
            T_dryer = max(T_ambient, T_dryer);

            % Transition: extruder requests material
            if extruder_request
                state = RELEASING;
                timer = 0;
            end

        case RELEASING  % ===========================================
            transfer_gate = 1;  % Transfer gate OPEN
            timer = timer + dt;

            % Dryer continues cooling
            Q_loss = h_dryer * A_dryer * (T_dryer - T_ambient);
            dT = -Q_loss / (m_dryer * Cp_dryer);
            T_dryer = T_dryer + dT * dt;
            T_dryer = max(T_ambient, T_dryer);

            % Transition: transfer complete
            if timer >= t_transfer
                state = EMPTY;
                timer = 0;
            end

    end  % switch

    %% --- ASSIGN OUTPUTS ---
    state_out         = state;
    T_dryer_out       = T_dryer;
    moisture_out      = moisture;
    contamination_out = contamination;
    timer_out         = timer;
    heater_state_out  = heater_state;

end