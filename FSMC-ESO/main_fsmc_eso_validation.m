%% MAIN_FSMC_ESO_VALIDATION

clear all; clc; close all;

%% Options
save_figures = true;

P = parameters();
n = P.n;

controllers = {'SMC', 'BL-SMC', 'STW', 'AF-SMC', 'SMC-ESO', 'FSMC-ESO'};
colors = {[0 0 0], [0.3 0.3 0.3], [0.6 0.2 0.6], ...
          [0.0 0.6 0.2], [0 0.4470 0.7410], [0.8500 0.3250 0.0980]};

output_folder = fullfile(pwd, 'FSMC_ESO_Validation');
if ~exist(output_folder, 'dir'); mkdir(output_folder); end

%% Part A: base case
fprintf('=== Part A: base case (no noise, no step) ===\n');
P.apply_step = false;
logs_base = struct();
for c = 1:length(controllers)
    fprintf('  Running %s ...\n', controllers{c});
    key = strrep(controllers{c}, '-', '_');
    logs_base.(key) = run_controller(controllers{c}, P, 42, false);
end

%% Part B: step rejection
fprintf('\n=== Part B: step rejection (no noise, with step) ===\n');
P.apply_step = true;
logs_step = struct();
for c = 1:length(controllers)
    fprintf('  Running %s ...\n', controllers{c});
    key = strrep(controllers{c}, '-', '_');
    logs_step.(key) = run_controller(controllers{c}, P, 42, false);
end

%% Part C: noise handling
fprintf('\n=== Part C: noise handling (with noise, no step) ===\n');
P.apply_step = false;
logs_noise = struct();
for c = 1:length(controllers)
    fprintf('  Running %s ...\n', controllers{c});
    key = strrep(controllers{c}, '-', '_');
    logs_noise.(key) = run_controller(controllers{c}, P, 42, true);
end

%% Part D: combined
fprintf('\n=== Part D: combined (with noise, with step) ===\n');
P.apply_step = true;
logs_full = struct();
for c = 1:length(controllers)
    fprintf('  Running %s ...\n', controllers{c});
    key = strrep(controllers{c}, '-', '_');
    logs_full.(key) = run_controller(controllers{c}, P, 42, true);
end

%% Part E: Monte Carlo
fprintf('\n=== Part E: Monte Carlo (N=%d, noise, step) ===\n', P.n_seeds);
mc = struct();
for c = 1:length(controllers)
    fprintf('  Running %s ...\n', controllers{c});
    rmse_all = zeros(P.n_seeds, n);
    TV_all   = zeros(P.n_seeds, n);
    HFE_all  = zeros(P.n_seeds, n);
    for s = 1:P.n_seeds
        log = run_controller(controllers{c}, P, 100 + s, true);
        rmse_all(s,:) = log.rmse;
        TV_all(s,:)   = log.TV;
        HFE_all(s,:)  = log.HFE;
    end
    key = strrep(controllers{c}, '-', '_');
    mc.(key).rmse_mean = mean(rmse_all, 1);  mc.(key).rmse_std = std(rmse_all, 0, 1);
    mc.(key).TV_mean   = mean(TV_all,   1);  mc.(key).TV_std   = std(TV_all,   0, 1);
    mc.(key).HFE_mean  = mean(HFE_all,  1);  mc.(key).HFE_std  = std(HFE_all,  0, 1);
end

%% Part F: ocean current pulse
fprintf('\n=== Part F: ocean current pulse (controller alone) ===\n');
P.apply_step       = false;
P.current_enabled  = true;
logs_current = struct();
for c = 1:length(controllers)
    fprintf('  Running %s ...\n', controllers{c});
    key = strrep(controllers{c}, '-', '_');
    logs_current.(key) = run_controller(controllers{c}, P, 42, true);
end
P.current_enabled = false;

%% Part G: encoder sweep
fprintf('\n=== Part G: encoder resolution sweep ===\n');
P.apply_step = false;
bits_sweep = [10, 12, 14, 16];
logs_bits = struct();
for b = bits_sweep
    P.encoder_bits = b;
    fprintf('  Running FSMC-ESO with %d bits ...\n', b);
    logs_bits.(sprintf('bits_%d', b)) = ...
        run_controller('FSMC-ESO', P, 42, true);
end
P.encoder_bits = 14;

%% Print all results
print_all_results(logs_base, logs_step, logs_noise, logs_full, ...
                  logs_current, mc, logs_bits, bits_sweep, controllers, P);

%% Figures
if save_figures
    fprintf('Generating figures ...\n');

    plots_controller('single_comparison', logs_base, controllers, colors, ...
                     output_folder, 'Base case (no step)', NaN, ...
                     'Fig_Baseline_Comparison.pdf');
    plots_controller('single_comparison', logs_step, controllers, colors, ...
                     output_folder, sprintf('Step rejection at $t = %.1f$ s', P.t_step), ...
                     P.t_step, 'Fig_Step_Comparison.pdf');

    plots_controller('eso_validation',       logs_noise.FSMC_ESO, output_folder);
    plots_controller('adaptive_lambdas',     logs_noise.FSMC_ESO, output_folder);
    plots_controller('control_surface',      logs_base.FSMC_ESO,  output_folder);
    plots_controller('noise_effect',         logs_base, logs_noise, controllers, colors, output_folder);
    plots_controller('lambda_noise_effect',  logs_base.FSMC_ESO, logs_noise.FSMC_ESO, output_folder);
    plots_controller('chattering_metrics',   mc, controllers, colors, output_folder);
    plots_controller('mc_bars',              mc, controllers, colors, output_folder, P.n_seeds);
    plots_controller('torque_spectrum',      logs_full, controllers, P, colors, output_folder);
    plots_controller('bits_sweep',           logs_bits, bits_sweep, output_folder);

    plots_controller('current_effect',       logs_current, controllers, colors, P, output_folder);
    plots_controller('current_torques',      logs_current, controllers, colors, P, output_folder);

    plots_controller('fuzzy_mfs',            output_folder);
    plots_controller('fuzzy_surface',        output_folder);
    plots_controller('k2_adaptation',        logs_full.AF_SMC, output_folder);

    fprintf('\nValidation complete. Figures in "%s".\n', output_folder);
end

%% ========================================================================
%  LOCAL SUBFUNCTIONS
%% ========================================================================

function print_all_results(logs_base, logs_step, logs_noise, logs_full, ...
                           logs_current, mc, logs_bits, bits_sweep, ...
                           controllers, P)

    sep  = repmat('=', 1, 72);
    dash = repmat('-', 1, 72);
    n = P.n;
    N_samples = round(P.t_end / P.Ts);

    fprintf('\n\n%s\n', sep);
    fprintf('          FSMC-ESO VALIDATION - FULL RESULTS\n');
    fprintf('%s\n', sep);

    %% Section 1
    fprintf('\n\n--- SECTION 1: RMSE [rad] PER PART (mean over joints) ---\n');
    fprintf('%-10s | %-12s %-12s %-12s %-12s\n', ...
            'Controller', 'A: base', 'B: step', 'C: noise', 'D: full');
    fprintf('%s\n', dash);
    for c = 1:length(controllers)
        key = strrep(controllers{c}, '-', '_');
        ra = mean(logs_base.(key).rmse);
        rb = mean(logs_step.(key).rmse);
        rc = mean(logs_noise.(key).rmse);
        rd = mean(logs_full.(key).rmse);
        fprintf('%-10s | %-12.4e %-12.4e %-12.4e %-12.4e\n', ...
                controllers{c}, ra, rb, rc, rd);
    end

    %% Section 2
    fprintf('\n\n--- SECTION 2: PER-JOINT RMSE [rad] (Part D: full) ---\n');
    fprintf('%-10s | %-12s %-12s %-12s %-12s | %-12s\n', ...
            'Controller', 'J1', 'J2', 'J3', 'J4', 'Mean');
    fprintf('%s\n', dash);
    for c = 1:length(controllers)
        key = strrep(controllers{c}, '-', '_');
        r = logs_full.(key).rmse;
        fprintf('%-10s | %-12.4e %-12.4e %-12.4e %-12.4e | %-12.4e\n', ...
                controllers{c}, r(1), r(2), r(3), r(4), mean(r));
    end

    %% Section 3
    fprintf('\n\n--- SECTION 3: PER-JOINT TV (Part C: noise, no step) ---\n');
    fprintf('%-10s | %-10s %-10s %-10s %-10s | %-10s\n', ...
            'Controller', 'J1', 'J2', 'J3', 'J4', 'Mean');
    fprintf('%s\n', dash);
    for c = 1:length(controllers)
        key = strrep(controllers{c}, '-', '_');
        v = logs_noise.(key).TV;
        fprintf('%-10s | %-10.4f %-10.4f %-10.4f %-10.4f | %-10.4f\n', ...
                controllers{c}, v(1), v(2), v(3), v(4), mean(v));
    end

    %% Section 4
    fprintf('\n\n--- SECTION 4: PER-JOINT HFE (Part C: noise, no step) ---\n');
    fprintf('%-10s | %-11s %-11s %-11s %-11s | %-11s\n', ...
            'Controller', 'J1', 'J2', 'J3', 'J4', 'Mean');
    fprintf('%s\n', dash);
    for c = 1:length(controllers)
        key = strrep(controllers{c}, '-', '_');
        h = logs_noise.(key).HFE;
        fprintf('%-10s | %-11.3e %-11.3e %-11.3e %-11.3e | %-11.3e\n', ...
                controllers{c}, h(1), h(2), h(3), h(4), mean(h));
    end

    %% Section 5
    fprintf('\n\n--- SECTION 5: MONTE CARLO (N=%d) - MEAN +/- STD ---\n', P.n_seeds);
    fprintf('\n  RMSE [rad]:\n');
    fprintf('  %-10s | %-15s %-15s %-15s %-15s\n', 'Controller', 'J1', 'J2', 'J3', 'J4');
    for c = 1:length(controllers)
        key = strrep(controllers{c}, '-', '_');
        m = mc.(key);
        fprintf('  %-10s | ', controllers{c});
        for i = 1:4, fprintf('%-7.2e+/-%-7.1e ', m.rmse_mean(i), m.rmse_std(i)); end
        fprintf('\n');
    end

    fprintf('\n  TV:\n');
    fprintf('  %-10s | %-15s %-15s %-15s %-15s\n', 'Controller', 'J1', 'J2', 'J3', 'J4');
    for c = 1:length(controllers)
        key = strrep(controllers{c}, '-', '_');
        m = mc.(key);
        fprintf('  %-10s | ', controllers{c});
        for i = 1:4, fprintf('%-7.2f+/-%-7.2f ', m.TV_mean(i), m.TV_std(i)); end
        fprintf('\n');
    end

    fprintf('\n  HFE:\n');
    fprintf('  %-10s | %-15s %-15s %-15s %-15s\n', 'Controller', 'J1', 'J2', 'J3', 'J4');
    for c = 1:length(controllers)
        key = strrep(controllers{c}, '-', '_');
        m = mc.(key);
        fprintf('  %-10s | ', controllers{c});
        for i = 1:4, fprintf('%-7.2e+/-%-7.1e ', m.HFE_mean(i), m.HFE_std(i)); end
        fprintf('\n');
    end

    %% Section 6
    fprintf('\n\n--- SECTION 6: ENCODER RESOLUTION SWEEP (FSMC-ESO) ---\n');
    fprintf('%-8s | %-14s %-14s %-14s\n', 'Bits', 'Mean TV', 'Mean HFE', 'Mean RMSE');
    fprintf('%s\n', dash);
    for b = 1:length(bits_sweep)
        key = sprintf('bits_%d', bits_sweep(b));
        l = logs_bits.(key);
        fprintf('%-8d | %-14.4f %-14.3e %-14.3e\n', ...
                bits_sweep(b), mean(l.TV), mean(l.HFE), mean(l.rmse));
    end

    %% Section 7
    fprintf('\n\n--- SECTION 7: ADAPTIVE SLOPE - CLEAN vs NOISY (end of run) ---\n');
    fprintf('%-6s | %-14s %-14s %-14s\n', 'Joint', 'lambda_clean', 'lambda_noisy', 'Delta');
    fprintf('%s\n', dash);
    lc = logs_base.FSMC_ESO.lambda(end, :);
    ln = logs_noise.FSMC_ESO.lambda(end, :);
    for i = 1:4
        fprintf('%-6d | %-14.4f %-14.4f %-+14.4f\n', i, lc(i), ln(i), ln(i)-lc(i));
    end
    fprintf('Mean   | %-14.4f %-14.4f %-+14.4f\n', ...
            mean(lc), mean(ln), mean(ln) - mean(lc));

    %% Section 8
    fprintf('\n\n--- SECTION 8: DIAGNOSTICS ---\n');
    fprintf('  x3 range (Part C, FSMC-ESO)      = [%.4f, %.4f]\n', ...
            min(logs_noise.FSMC_ESO.x3(:)), max(logs_noise.FSMC_ESO.x3(:)));
    fprintf('  d_total range (Part C, FSMC-ESO) = [%.4f, %.4f]\n', ...
            min(logs_noise.FSMC_ESO.d_total(:)), max(logs_noise.FSMC_ESO.d_total(:)));
    fprintf('  x3 estimation error (max abs)    = %.4f\n', ...
            max(abs(logs_noise.FSMC_ESO.x3(:) - logs_noise.FSMC_ESO.d_total(:))));
    fprintf('  s_dot max (Part D, FSMC-ESO)     = %.4f\n', logs_full.FSMC_ESO.s_dot_max);

    %% Section 9
    fprintf('\n\n--- SECTION 9: SATURATION ACROSS SCENARIOS [%% of time] ---\n');
    scenarios = {'A', 'B', 'C', 'D', 'F'};
    logs_set  = {logs_base, logs_step, logs_noise, logs_full, logs_current};

    for c = 1:length(controllers)
        key = strrep(controllers{c}, '-', '_');
        fprintf('\n  %s:\n', controllers{c});
        fprintf('  %-3s | %-6s %-6s %-6s %-6s | %-8s\n', 'Sc', 'J1', 'J2', 'J3', 'J4', 'Total');
        for s = 1:length(scenarios)
            l = logs_set{s}.(key);
            pct = 100 * l.sat_count / N_samples;
            fprintf('  %-3s | %-6.3f %-6.3f %-6.3f %-6.3f | %-8.3f\n', ...
                    scenarios{s}, pct(1), pct(2), pct(3), pct(4), sum(pct));
        end
    end

    %% Section 10
    fprintf('\n\n--- SECTION 10: TORQUE EFFORT ACROSS SCENARIOS [N.m] ---\n');
    for c = 1:length(controllers)
        key = strrep(controllers{c}, '-', '_');
        fprintf('\n  %s:\n', controllers{c});

        fprintf('  Peak torque:\n');
        fprintf('  %-3s | %-7s %-7s %-7s %-7s | %-10s\n', ...
                'Sc', 'J1', 'J2', 'J3', 'J4', 'Max %');
        for s = 1:length(scenarios)
            l = logs_set{s}.(key);
            tp = l.tau_peak;
            pct_max = 100 * max(tp ./ P.tau_max');
            fprintf('  %-3s | %-7.3f %-7.3f %-7.3f %-7.3f | %-10.1f\n', ...
                    scenarios{s}, tp(1), tp(2), tp(3), tp(4), pct_max);
        end
        fprintf('  lim | %-7.1f %-7.1f %-7.1f %-7.1f |\n', ...
                P.tau_max(1), P.tau_max(2), P.tau_max(3), P.tau_max(4));

        fprintf('  RMS torque:\n');
        fprintf('  %-3s | %-7s %-7s %-7s %-7s | %-10s\n', ...
                'Sc', 'J1', 'J2', 'J3', 'J4', 'Total');
        for s = 1:length(scenarios)
            l = logs_set{s}.(key);
            tr = l.tau_rms;
            fprintf('  %-3s | %-7.3f %-7.3f %-7.3f %-7.3f | %-10.3f\n', ...
                    scenarios{s}, tr(1), tr(2), tr(3), tr(4), sum(tr));
        end
    end

    %% Section 11
    fprintf('\n\n--- SECTION 11: RELATIVE IMPROVEMENT (Part C) ---\n');
    fprintf('  Reference: SMC-ESO\n');
    fprintf('%-6s | %-12s %-12s %-12s\n', 'Metric', 'SMC-ESO', 'FSMC-ESO', 'Change [%%]');
    fprintf('%s\n', dash);
    smc_tv  = mean(logs_noise.SMC_ESO.TV);    fsmc_tv = mean(logs_noise.FSMC_ESO.TV);
    smc_hf  = mean(logs_noise.SMC_ESO.HFE);   fsmc_hf = mean(logs_noise.FSMC_ESO.HFE);
    smc_rm  = mean(logs_noise.SMC_ESO.rmse);  fsmc_rm = mean(logs_noise.FSMC_ESO.rmse);
    fprintf('%-6s | %-12.4f %-12.4f %-+12.2f\n', 'TV',  smc_tv, fsmc_tv, (fsmc_tv-smc_tv)/smc_tv*100);
    fprintf('%-6s | %-12.3e %-12.3e %-+12.2f\n', 'HFE', smc_hf, fsmc_hf, (fsmc_hf-smc_hf)/smc_hf*100);
    fprintf('%-6s | %-12.4e %-12.4e %-+12.2f\n', 'RMSE',smc_rm, fsmc_rm, (fsmc_rm-smc_rm)/smc_rm*100);

    fprintf('\n  Reference: SMC\n');
    fprintf('%-6s | %-12s %-12s %-12s\n', 'Metric', 'SMC', 'FSMC-ESO', 'Change [%%]');
    fprintf('%s\n', dash);
    smc_tv2 = mean(logs_noise.SMC.TV);   smc_hf2 = mean(logs_noise.SMC.HFE);   smc_rm2 = mean(logs_noise.SMC.rmse);
    fprintf('%-6s | %-12.4f %-12.4f %-+12.2f\n', 'TV',  smc_tv2, fsmc_tv, (fsmc_tv-smc_tv2)/smc_tv2*100);
    fprintf('%-6s | %-12.3e %-12.3e %-+12.2f\n', 'HFE', smc_hf2, fsmc_hf, (fsmc_hf-smc_hf2)/smc_hf2*100);
    fprintf('%-6s | %-12.4e %-12.4e %-+12.2f\n', 'RMSE',smc_rm2, fsmc_rm, (fsmc_rm-smc_rm2)/smc_rm2*100);

    %% Section 12
    fprintf('\n\n--- SECTION 12: OCEAN CURRENT PULSE (Part F) ---\n');
    fprintf('  Current window: [%.2f, %.2f] s | Magnitude: [%s] rad/s\n', ...
            P.current_window(1), P.current_window(2), num2str(P.current_magnitude'));
    fprintf('%s\n', dash);

    fprintf('\n  Mean RMSE [rad] before / during / after the pulse:\n');
    fprintf('  %-10s | %-13s %-13s %-13s | %-13s\n', ...
            'Controller', 'Pre-window', 'Window', 'Post-window', 'Window/Pre');
    fprintf('  %s\n', dash);
    for c = 1:length(controllers)
        key = strrep(controllers{c}, '-', '_');
        l = logs_current.(key);
        r_pre = mean(l.rmse_pre_current);
        r_win = mean(l.rmse_window);
        r_pst = mean(l.rmse_post_current);
        fprintf('  %-10s | %-13.4e %-13.4e %-13.4e | %-13.2f\n', ...
                controllers{c}, r_pre, r_win, r_pst, r_win/r_pre);
    end

    fprintf('\n  Peak torque during pulse [N.m]:\n');
    fprintf('  %-10s | %-8s %-8s %-8s %-8s | %-8s\n', ...
            'Controller', 'J1', 'J2', 'J3', 'J4', 'Max');
    fprintf('  %s\n', dash);
    for c = 1:length(controllers)
        key = strrep(controllers{c}, '-', '_');
        tp = logs_current.(key).tau_peak_window;
        fprintf('  %-10s | %-8.3f %-8.3f %-8.3f %-8.3f | %-8.3f\n', ...
                controllers{c}, tp(1), tp(2), tp(3), tp(4), max(tp));
    end

    fprintf('\n  RMS torque during pulse [N.m]:\n');
    fprintf('  %-10s | %-8s %-8s %-8s %-8s | %-8s\n', ...
            'Controller', 'J1', 'J2', 'J3', 'J4', 'Total');
    fprintf('  %s\n', dash);
    for c = 1:length(controllers)
        key = strrep(controllers{c}, '-', '_');
        l = logs_current.(key);
        t1 = P.current_window(1); t2 = P.current_window(2);
        idx_win = l.t >= t1 & l.t <= t2;
        tr_win  = sqrt(mean(l.tau(idx_win, :).^2, 1));
        fprintf('  %-10s | %-8.3f %-8.3f %-8.3f %-8.3f | %-8.3f\n', ...
                controllers{c}, tr_win(1), tr_win(2), tr_win(3), tr_win(4), sum(tr_win));
    end

    fprintf('\n  ESO estimation during pulse (FSMC-ESO):\n');
    fprintf('    peak |x3|          = [%.3f, %.3f, %.3f, %.3f]\n', ...
            logs_current.FSMC_ESO.x3_peak_window);
    fprintf('    peak |d_total|     = [%.3f, %.3f, %.3f, %.3f]\n', ...
            logs_current.FSMC_ESO.d_total_peak_window);

    fprintf('\n%s\n', sep);
    fprintf('                     END OF RESULTS\n');
    fprintf('%s\n\n', sep);
end
