% ========================================================================
% MAIN_MONTE_CARLO - Monte Carlo robustness campaign
% ========================================================================
clear all; clc; close all;

script_path = mfilename('fullpath');
if isempty(script_path), script_dir = pwd; else, script_dir = fileparts(script_path); end
addpath(genpath(script_dir));

deps = {'params_fapf_solo','kinematics_fapf_solo','dynamics_fapf_solo', ...
        'tracker_pb_solo','planner_pb_solo','simulations','plots','save_fig_pdf'};
missing = {};
for i = 1:numel(deps)
    if isempty(which(deps{i})), missing{end+1} = deps{i}; end %#ok<SAGROW>
end
if ~isempty(missing)
    error('Missing functions in path: %s', strjoin(missing, ', '));
end

fprintf('============================================================\n');
fprintf('   MONTE CARLO ROBUSTNESS CAMPAIGN\n');
fprintf('   3 groups (N=1,2,3) x 20 seeds = 60 scenarios\n');
fprintf('============================================================\n');

P  = params_fapf_solo();
K  = kinematics_fapf_solo();
D  = dynamics_fapf_solo(K);
TR = tracker_pb_solo(D);
PL = planner_pb_solo(K, P);

K.workspace_check(P.robot);
D.verify(P.robot, P.hydro);

tic;
campaign = simulations('stress_test', P, K, D, TR, PL);
fprintf('\n[Campaign completed in %.1f s]\n', toc);

if ~exist('results_mc','dir'), mkdir('results_mc'); end
save('results_mc/campaign.mat', 'campaign', 'P');
fprintf('Results saved to results_mc/campaign.mat\n');

plots('monte_carlo', campaign, P, K);

fprintf('\n============================================================\n');
fprintf('   CAMPAIGN COMPLETED SUCCESSFULLY\n');
fprintf('============================================================\n');
