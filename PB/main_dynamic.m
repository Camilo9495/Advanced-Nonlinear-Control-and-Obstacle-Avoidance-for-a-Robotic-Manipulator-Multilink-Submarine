% ========================================================================
% MAIN_DYNAMIC - Unified entry point
% ========================================================================
clear all; clc; close all;

% ---- Control flags ----
RUN_STATIC      = true;
RUN_DYNAMIC     = true;
RUN_STRESS_TEST = true;

fprintf('========================================\n');
fprintf('   INTEGRATED VALIDATION + MONTE CARLO\n');
fprintf('   PB planner - Point B + Point D\n');
fprintf('========================================\n');

P  = params_fapf_solo();
K  = kinematics_fapf_solo();
D  = dynamics_fapf_solo(K);
TR = tracker_pb_solo(D);
PL = planner_pb_solo(K, P);

K.workspace_check(P.robot);
D.verify(P.robot, P.hydro);

results_static  = struct();
results_dynamic = struct();
campaign        = [];

if RUN_STATIC
    fprintf('\n>>> PART 1: Static simulation (E1)\n');
    results_static = simulations('static', P, K, D, TR, PL);
    results_static.K_handle = K;
    metrics('static', results_static, P);
    plots('static', results_static, P);
else
    fprintf('\n>>> PART 1: [SKIP] Static simulation\n');
end

if RUN_DYNAMIC
    fprintf('\n>>> PART 2: Dynamic simulation (E2, E3, E4)\n');
    results_dynamic = simulations('dynamic', P, K, D, TR, PL);
    results_dynamic.K_handle = K;
    metrics('dynamic', results_dynamic, P);
    plots('dynamic', results_dynamic, P);
else
    fprintf('\n>>> PART 2: [SKIP] Dynamic simulation\n');
end

if RUN_STATIC
    fprintf('\n>>> PART 1.5: Structural analyses\n');
    if RUN_DYNAMIC && isfield(results_dynamic,'E3')
        plots('pb_analyses', results_static, P, results_dynamic.E3);
        fprintf('    whole-body from: dynamic E3\n');
    else
        plots('pb_analyses', results_static, P);
        fprintf('    whole-body from: static E1 (dynamic E3 not available)\n');
    end
else
    fprintf('\n>>> PART 1.5: [SKIP] Structural analyses (need static)\n');
end

if RUN_STRESS_TEST
    fprintf('\n>>> PART 3: Monte Carlo campaign (N=1,2,3 x 20 seeds)\n');
    tic;
    campaign = simulations('stress_test', P, K, D, TR, PL);
    fprintf('    [campaign completed in %.1f s]\n', toc);
else
    fprintf('\n>>> PART 3: [SKIP] Monte Carlo campaign\n');
end

if isfield(results_static,'E2') && isfield(results_dynamic,'E4') && isfield(results_dynamic,'E4_current')
    fprintf('\n>>> PART 4: Consolidated figures\n');
    plots('stress_test', P, K, D, TR, PL, campaign, results_static, results_dynamic);
else
    fprintf('\n>>> PART 4: [SKIP] No data for consolidated figures\n');
end

if ~exist('results_consolidated','dir'), mkdir('results_consolidated'); end
save('results_consolidated/results.mat', ...
     'results_static', 'results_dynamic', 'campaign', 'P');
fprintf('\nOK saved to results_consolidated/results.mat\n');

fprintf('\n========================================\n');
fprintf('   FINAL SUMMARY\n');
fprintf('========================================\n');

fprintf('\n[Point B] Integrated validation:\n');
if isfield(results_static,'E2')
    r = results_static.E2;
    e = r.q_r - r.q;
    fprintf('  E1 (static)        : RMSE = %.4f rad, rho_qr = %.4f m, max|tau| = %.2f N m\n', ...
        sqrt(mean(e(:).^2)), min(r.rho_min_qr), max(abs(r.tau(:))));
end
if isfield(results_dynamic,'E3')
    r = results_dynamic.E3;
    e = r.q_r - r.q;
    fprintf('  E2 (1 moving)      : RMSE = %.4f rad, rho_qr = %.4f m, max|tau| = %.2f N m\n', ...
        sqrt(mean(e(:).^2)), min(r.rho_min_qr), max(abs(r.tau(:))));
end
if isfield(results_dynamic,'E4')
    r = results_dynamic.E4;
    e = r.q_r - r.q;
    fprintf('  E3 (2 moving)      : RMSE = %.4f rad, rho_qr = %.4f m, max|tau| = %.2f N m\n', ...
        sqrt(mean(e(:).^2)), min(r.rho_min_qr), max(abs(r.tau(:))));
end
if isfield(results_dynamic,'E4_current')
    r = results_dynamic.E4_current;
    e = r.q_r - r.q;
    fprintf('  E4 (2 mov + curr)  : RMSE = %.4f rad, rho_qr = %.4f m, rho_q = %.4f m, max|tau| = %.2f N m\n', ...
        sqrt(mean(e(:).^2)), min(r.rho_min_qr), min(r.rho_min_q), max(abs(r.tau(:))));
    if min(r.rho_min_q) > 0.30
        fprintf('                       Safety (actual robot): OK\n');
    elseif min(r.rho_min_q) > 0.05
        fprintf('                       Safety (actual robot): WARN\n');
    else
        fprintf('                       Safety (actual robot): FAIL\n');
    end
end

if ~isempty(campaign)
    fprintf('\n[Point D] Monte Carlo campaign:\n');
    for iN = 1:numel(campaign.N_list)
        r = campaign.results{iN};
        fprintf('  N=%d: OK %2d/%2d (%.1f%%) | rho_qr = %.4f +/- %.4f m\n', ...
            r.N, sum(r.ok), campaign.n_seeds, 100*mean(r.ok), ...
            mean(r.rho_qr), std(r.rho_qr));
    end
end

fprintf('\n========================================\n');
fprintf('   COMPLETED\n');
fprintf('========================================\n');
