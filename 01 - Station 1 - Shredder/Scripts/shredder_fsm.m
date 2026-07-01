function [state_out, motor_cmd, speed_cmd, direction, alarm, retry_count_out, jam_timer_out, infeed_gate] = ...
    shredder_fsm(state_in, motor_current, hopper_level, system_run, guard_closed, operator_reset, retry_count_in, jam_timer_in, dt, infeed_gate)
%% SHREDDER_FSM  Finite State Machine for Shredder Station
%
%  This function implements the jam detection and recovery logic
%  for the shredder motor. It is called at each simulation timestep.
%
%  INPUTS:
%    state_in       - Current state (integer 0-5)
%    motor_current  - Measured motor current (A) from sensor AI-101
%    hopper_level   - Current hopper level (units) 
%    system_run     - System run command (boolean)
%    guard_closed   - Safety guard interlock (boolean)
%    operator_reset - Operator fault reset button (boolean)
%    retry_count_in - Current retry counter (integer)
%    jam_timer_in   - Current jam/reverse/wait timer (seconds)
%    dt             - Simulation timestep (seconds)
%
%  OUTPUTS:
%    state_out      - Next state (integer 0-5)
%    motor_cmd      - Motor enable command: 0=OFF, 1=ON
%    speed_cmd      - Speed reference: 0.0 to 1.0 (magnitude)
%    direction      - Motor direction: 0=Forward, 1=Reverse
%    alarm          - Alarm level: 0=None, 1=Warning, 2=Fault
%    retry_count_out- Updated retry counter
%    jam_timer_out  - Updated timer value
%    infeed_gate    - Infeed gate command: 0=Closed, 1=Open

    %% --- STATE DEFINITIONS ---
    IDLE         = 0;
    RUNNING      = 1;
    JAM_DETECTED = 2;
    REVERSING    = 3;
    RETRY_WAIT   = 4;
    FAULT        = 5;

    %% --- PARAMETER CONSTANTS (must match init_shredder_params.m) ---
    I_jam           = 10.0;     % A — jam threshold
    I_warn          = 8.0;      % A — warning threshold
    t_jam_confirm   = 2.0;      % s
    t_reverse_pulse = 3.0;      % s
    t_retry_wait    = 1.0;      % s
    max_retries     = 3;
    speed_forward   = 1.0;
    speed_reverse_mag = 0.6;    % magnitude (direction handled separately)
    hopper_high     = 80;
    hopper_low      = 20;

    %% --- INITIALIZE OUTPUTS ---
    state = state_in;
    motor_cmd = 0;
    speed_cmd = 0;
    direction = 0;          % 0 = forward
    alarm = 0;
    retry_count = retry_count_in;
    jam_timer = jam_timer_in;

    %% --- SAFETY INTERLOCK CHECK ---
    % Guard must be closed for motor to run
    if ~guard_closed
        motor_cmd = 0;
        speed_cmd = 0;
        alarm = 2;  % Fault — safety violation
        state = IDLE;
        jam_timer = 0;
        retry_count = 0;
        % Early return via output assignment below
    else

    %% --- STATE MACHINE LOGIC ---
    switch state

        case IDLE  % ============================================
            motor_cmd = 0;
            speed_cmd = 0;
            direction = 0;
            alarm = 0;
            jam_timer = 0;

            % Transition to RUNNING
            if system_run && guard_closed && hopper_level > hopper_low
                state = RUNNING;
                retry_count = 0;
            end

            % Manage infeed gate
            if hopper_level < hopper_high
                infeed_gate = 1;  % Open gate to accept material
            end

        case RUNNING  % =========================================
            motor_cmd = 1;
            speed_cmd = speed_forward;
            direction = 0;  % Forward
            alarm = 0;

            % --- Hopper level management ---
            if hopper_level >= hopper_high
                infeed_gate = 0;  % Close infeed, hopper full
            elseif hopper_level <= hopper_low
                infeed_gate = 1;  % Open infeed urgently
           % else
              %  infeed_gate = 1;  % Normal operation, accept material
            end

            % --- Jam monitoring ---
            if motor_current > I_jam
                jam_timer = jam_timer + dt;
                if jam_timer >= t_jam_confirm
                    state = JAM_DETECTED;
                    jam_timer = 0;
                end
            else
                jam_timer = 0;  % Reset timer if current drops below threshold
            end

            % --- Warning level (non-critical) ---
            if motor_current > I_warn
                alarm = 1;  % Warning — approaching jam
            end

            % --- System stop command ---
            if ~system_run
                state = IDLE;
                jam_timer = 0;
            end

        case JAM_DETECTED  % ====================================
            motor_cmd = 0;          % Stop immediately
            speed_cmd = 0;
            direction = 0;
            alarm = 1;              % Warning alarm
            infeed_gate = 0;        % Stop feeding material

            % Immediate transition to REVERSING
            state = REVERSING;
            jam_timer = 0;

        case REVERSING  % =======================================
            motor_cmd = 1;
            speed_cmd = speed_reverse_mag;   % 60% speed
            direction = 1;                    % REVERSE
            alarm = 1;
            infeed_gate = 0;

            jam_timer = jam_timer + dt;

            if jam_timer >= t_reverse_pulse
                motor_cmd = 0;
                speed_cmd = 0;
                jam_timer = 0;
                retry_count = retry_count + 1;

                if retry_count >= max_retries
                    state = FAULT;
                else
                    state = RETRY_WAIT;
                end
            end

        case RETRY_WAIT  % ======================================
            motor_cmd = 0;
            speed_cmd = 0;
            direction = 0;
            alarm = 1;
            infeed_gate = 0;

            jam_timer = jam_timer + dt;

            if jam_timer >= t_retry_wait
                state = RUNNING;
                jam_timer = 0;
            end

        case FAULT  % ===========================================
            motor_cmd = 0;
            speed_cmd = 0;
            direction = 0;
            alarm = 2;              % FAULT alarm
            infeed_gate = 0;

            % Only operator reset can exit this state
            if operator_reset
                state = IDLE;
                retry_count = 0;
                jam_timer = 0;
            end

    end  % switch
    end  % guard check

    %% --- ASSIGN OUTPUTS ---
    state_out = state;
    retry_count_out = retry_count;
    jam_timer_out = jam_timer;

end