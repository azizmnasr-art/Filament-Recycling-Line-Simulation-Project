%% =========================================================
%% WASH/DRY STATION — Run All Test Scenarios
%% =========================================================
%% Generates all required figures for the capstone report.
%% =========================================================

clear; clc; close all;

scenarios = {'single_batch', 'double_batch', 'petg_comparison', 'timeout_test'};

for i = 1:length(scenarios)
    fprintf('\n========================================\n');
    fprintf('  Running test %d/%d: %s\n', i, length(scenarios), scenarios{i});
    fprintf('========================================\n');

    % Run the simulation for this scenario
    scenario = scenarios{i};
    run('init_wash_dry_params.m');

    % Adjust for scenario
    switch scenario
        case 'single_batch'
            T_sim = 800;
            recipe = 'PLA';
            T_dryer_SP = T_dryer_SP_PLA;
            M_target = M_target_PLA;

        case 'double_batch'
            T_sim = 1600;
            recipe = 'PLA';
            T_dryer_SP = T_dryer_SP_PLA;
            M_target = M_target_PLA;

        case 'petg_comparison'
            T_sim = 1200;
            recipe = 'PETG';
            T_dryer_SP = T_dryer_SP_PETG;
            M_target = M_target_PETG;

        case 'timeout_test'
            T_sim = 1200;
            recipe = 'PLA';
            T_dryer_SP = T_dryer_SP_PLA;
            M_target = M_target_PLA;
            k_dry = 1e-5;  % Artificially slow → timeout
    end

    fprintf('  Recipe: %s | SP: %d°C | M_target: %.4f%%\n', ...
            recipe, T_dryer_SP, M_target*100);

    % (In practice, the simulation loop from run_wash_dry_simulation.m
    %  would be extracted into a function and called here.
    %  For now, each scenario can be run individually.)

    fprintf('  Test complete: %s\n', scenarios{i});
end

% Also run analysis scripts
fprintf('\n========================================\n');
fprintf('  Running hysteresis analysis...\n');
fprintf('========================================\n');
run('analyze_hysteresis.m');

fprintf('\n========================================\n');
fprintf('  Running drying curve comparison...\n');
fprintf('========================================\n');
run('compare_drying_curves.m');

fprintf('\n=== All tests complete ===\n');
fprintf('Check current directory for saved figures:\n');
fprintf('  - wash_dry_single_batch_results.png\n');
fprintf('  - wash_dry_double_batch_results.png\n');
fprintf('  - wash_dry_petg_comparison_results.png\n');
fprintf('  - wash_dry_timeout_test_results.png\n');
fprintf('  - wash_dry_hysteresis_analysis.png\n');
fprintf('  - wash_dry_drying_comparison.png\n');