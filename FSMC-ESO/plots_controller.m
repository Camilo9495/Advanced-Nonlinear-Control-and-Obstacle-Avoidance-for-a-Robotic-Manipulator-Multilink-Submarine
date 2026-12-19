function plots_controller(mode, varargin)
% PLOTS_CONTROLLER Unified figure dispatcher for FSMC-ESO validation
    switch lower(mode)
        case 'single_comparison',    plot_single_comparison(varargin{:});
        case 'eso_validation',       plot_eso_validation(varargin{:});
        case 'adaptive_lambdas',     plot_adaptive_lambdas(varargin{:});
        case 'control_surface',      plot_control_surface(varargin{:});
        case 'noise_effect',         plot_noise_effect(varargin{:});
        case 'lambda_noise_effect',  plot_lambda_noise_effect(varargin{:});
        case 'chattering_metrics',   plot_chattering_metrics(varargin{:});
        case 'mc_bars',              plot_mc_bars(varargin{:});
        case 'torque_spectrum',      plot_torque_spectrum(varargin{:});
        case 'bits_sweep',           plot_bits_sweep(varargin{:});
        case 'current_effect',       plot_current_effect(varargin{:});
        case 'current_torques',      plot_current_torques(varargin{:});
        case 'fuzzy_mfs',            plot_fuzzy_mfs(varargin{:});
        case 'fuzzy_surface',        plot_fuzzy_surface(varargin{:});
        case 'k2_adaptation',        plot_k2_adaptation(varargin{:});
        otherwise
            error('plots_controller:UnknownMode', 'Unknown mode: %s', mode);
    end
end

% ========================================================================
function plot_single_comparison(logs, controllers, colors, folder, ...
                                title_prefix, t_step, filename)

    fig = figure('Name', title_prefix, 'Position', [50, 50, 1200, 900]);

    ax1 = subplot(3,1,1); hold on; grid on; box on;
    for c = 1:length(controllers)
        l = logs.(strrep(controllers{c}, '-', '_'));
        plot(ax1, l.t, l.e(:,1), 'Color', colors{c}, 'LineWidth', 1.4, ...
             'DisplayName', controllers{c});
    end
    if ~isnan(t_step)
        xline(ax1, t_step, 'k--', 'LineWidth', 1.5, 'HandleVisibility', 'off');
    end
    xlabel(ax1, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax1, '$e_1(t)$ [rad]', 'Interpreter', 'latex', 'FontSize', 12);
    title(ax1, sprintf('Joint 1 tracking error: %s', title_prefix), ...
          'Interpreter', 'latex', 'FontSize', 11);
    legend(ax1, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);
    text(ax1, 0.02, 0.95, '(a)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    ax2 = subplot(3,1,2); hold on; grid on; box on;
    for c = 1:length(controllers)
        l = logs.(strrep(controllers{c}, '-', '_'));
        plot(ax2, l.t, l.e(:,4), 'Color', colors{c}, 'LineWidth', 1.4, ...
             'DisplayName', controllers{c});
    end
    if ~isnan(t_step)
        xline(ax2, t_step, 'k--', 'LineWidth', 1.5, 'HandleVisibility', 'off');
    end
    xlabel(ax2, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax2, '$e_4(t)$ [rad]', 'Interpreter', 'latex', 'FontSize', 12);
    title(ax2, sprintf('Joint 4 tracking error: %s', title_prefix), ...
          'Interpreter', 'latex', 'FontSize', 11);
    legend(ax2, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);
    text(ax2, 0.02, 0.95, '(b)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    ax3 = subplot(3,1,3); hold on; grid on; box on;
    for c = 1:length(controllers)
        l = logs.(strrep(controllers{c}, '-', '_'));
        e_norm = sqrt(sum(l.e.^2, 2));
        plot(ax3, l.t, e_norm, 'Color', colors{c}, 'LineWidth', 1.4, ...
             'DisplayName', controllers{c});
    end
    if ~isnan(t_step)
        xline(ax3, t_step, 'k--', 'LineWidth', 1.5, 'HandleVisibility', 'off');
    end
    xlabel(ax3, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax3, '$\|e(t)\|$ [rad]', 'Interpreter', 'latex', 'FontSize', 12);
    title(ax3, sprintf('Error norm across all joints: %s', title_prefix), ...
          'Interpreter', 'latex', 'FontSize', 11);
    legend(ax3, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);
    text(ax3, 0.02, 0.95, '(c)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    exportgraphics(fig, fullfile(folder, filename), ...
                   'ContentType', 'image', 'Resolution', 300);
    fprintf('  %s exported.\n', filename);
end

% ========================================================================
function plot_eso_validation(log_f, folder)
    fig = figure('Name', 'ESO Validation', ...
                 'Position', [100, 50, 1000, 700]);
    colors = [0 0.4470 0.7410; 0.8500 0.3250 0.0980; ...
              0.4660 0.6740 0.1880; 0.4940 0.1840 0.5560];

    ax1 = subplot(2,1,1); hold on; grid on; box on;
    plot(ax1, log_f.t, log_f.d_total(:,1), 'k-', 'LineWidth', 1.5, ...
         'DisplayName', 'Total $d_1(t)$');
    plot(ax1, log_f.t, log_f.x3(:,1), '--', 'Color', colors(2,:), ...
         'LineWidth', 1.5, 'DisplayName', 'Estimated $\hat{x}_{3,1}(t)$');
    xlabel(ax1, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax1, 'Magnitude', 'Interpreter', 'latex', 'FontSize', 12);
    legend(ax1, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);
    title(ax1, 'ESO on Joint 1: total disturbance vs estimate', ...
          'Interpreter', 'latex', 'FontSize', 11);
    text(ax1, 0.02, 0.95, '(a)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    ax2 = subplot(2,1,2); hold on; grid on; box on;
    for i = 1:4
        plot(ax2, log_f.t, log_f.d_total(:,i) - log_f.x3(:,i), ...
             'Color', colors(i,:), 'LineWidth', 1.5, ...
             'DisplayName', sprintf('$e_{%d}$', i));
    end
    xlabel(ax2, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax2, '$d_i - \hat{x}_{3,i}$', 'Interpreter', 'latex', 'FontSize', 12);
    legend(ax2, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);
    text(ax2, 0.02, 0.95, '(b)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    exportgraphics(fig, fullfile(folder, 'Fig_ESO_Validation.pdf'), ...
                   'ContentType', 'vector');
    fprintf('  ESO validation exported.\n');
end

% ========================================================================
function plot_adaptive_lambdas(log_f, folder)
    fig = figure('Name', 'Adaptive Lambdas', 'Position', [200, 50, 700, 500]);
    colors = [0 0.4470 0.7410; 0.8500 0.3250 0.0980; ...
              0.4660 0.6740 0.1880; 0.4940 0.1840 0.5560];

    ax1 = axes(fig); hold on; grid on; box on;
    for i = 1:4
        plot(ax1, log_f.t, log_f.lambda(:,i), 'Color', colors(i,:), ...
             'LineWidth', 1.5, 'DisplayName', sprintf('$\\lambda_{%d}(t)$', i));
    end
    xlabel(ax1, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax1, '$\lambda(t)$', 'Interpreter', 'latex', 'FontSize', 12);
    legend(ax1, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);

    exportgraphics(fig, fullfile(folder, 'Fig_Adaptive_Lambdas.pdf'), ...
                   'ContentType', 'vector');
    fprintf('  Adaptive lambdas exported.\n');
end

% ========================================================================
function plot_control_surface(log_f, folder)
    fig = figure('Name', 'Control & Sliding Surface', ...
                 'Position', [150, 50, 800, 600]);
    colors = [0 0.4470 0.7410; 0.8500 0.3250 0.0980; ...
              0.4660 0.6740 0.1880; 0.4940 0.1840 0.5560];

    ax1 = subplot(2,1,1); hold on; grid on; box on;
    for i = 1:4
        plot(ax1, log_f.t, log_f.tau(:,i), 'Color', colors(i,:), ...
             'LineWidth', 1.5, 'DisplayName', sprintf('$\\tau_{%d}$', i));
    end
    xlabel(ax1, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax1, '$\tau(t)$ [Nm]', 'Interpreter', 'latex', 'FontSize', 12);
    legend(ax1, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);
    text(ax1, 0.02, 0.95, '(a)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    ax2 = subplot(2,1,2); hold on; grid on; box on;
    for i = 1:4
        plot(ax2, log_f.t, log_f.s(:,i), 'Color', colors(i,:), ...
             'LineWidth', 1.5, 'DisplayName', sprintf('$s_{%d}$', i));
    end
    xlabel(ax2, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax2, '$s(t)$', 'Interpreter', 'latex', 'FontSize', 12);
    legend(ax2, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);
    text(ax2, 0.02, 0.95, '(b)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    exportgraphics(fig, fullfile(folder, 'Fig_Control_Surface.pdf'), ...
                   'ContentType', 'vector');
    fprintf('  Control & sliding surface exported.\n');
end

% ========================================================================
function plot_noise_effect(logs_clean, logs_noisy, controllers, colors, folder)
    fig = figure('Name', 'Noise Effect', 'Position', [50, 50, 1200, 900]);

    ax1 = subplot(3,1,1); hold on; grid on; box on;
    lc = logs_clean.FSMC_ESO;
    ln = logs_noisy.FSMC_ESO;
    plot(ax1, lc.t, lc.e(:,4), 'Color', colors{5}, ...
         'LineWidth', 1.4, 'DisplayName', 'FSMC-ESO (no noise)');
    plot(ax1, ln.t, ln.e(:,4), 'Color', colors{6}, ...
         'LineWidth', 1.0, 'DisplayName', 'FSMC-ESO (encoder noise)');
    xlabel(ax1, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax1, '$e_4(t)$ [rad]', 'Interpreter', 'latex', 'FontSize', 12);
    title(ax1, 'Joint 4 tracking error: robust to encoder noise', ...
          'Interpreter', 'latex', 'FontSize', 11);
    legend(ax1, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);
    text(ax1, 0.02, 0.95, '(a)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    ax2 = subplot(3,1,2); hold on; grid on; box on;
    plot(ax2, lc.t, lc.tau(:,4), 'Color', colors{5}, ...
         'LineWidth', 1.2, 'DisplayName', 'FSMC-ESO (no noise)');
    plot(ax2, ln.t, ln.tau(:,4), 'Color', colors{6}, ...
         'LineWidth', 1.0, 'DisplayName', 'FSMC-ESO (encoder noise)');
    xlabel(ax2, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax2, '$\tau_4(t)$ [Nm]', 'Interpreter', 'latex', 'FontSize', 12);
    title(ax2, 'Joint 4 torque: chattering amplification by encoder noise', ...
          'Interpreter', 'latex', 'FontSize', 11);
    legend(ax2, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);
    text(ax2, 0.02, 0.95, '(b)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    ax3 = subplot(3,1,3); hold on; grid on; box on;
    n_ctrl = length(controllers);
    TV_clean = zeros(1, n_ctrl);
    TV_noisy = zeros(1, n_ctrl);
    for c = 1:n_ctrl
        key = strrep(controllers{c}, '-', '_');
        TV_clean(c) = mean(logs_clean.(key).TV);
        TV_noisy(c) = mean(logs_noisy.(key).TV);
    end
    bar_data = [TV_clean(:), TV_noisy(:)];
    b = bar(ax3, bar_data, 'grouped');
    b(1).FaceColor = [0.5 0.5 0.5];
    b(2).FaceColor = [0.85 0.33 0.10];
    set(ax3, 'XTick', 1:n_ctrl, ...
             'XTickLabel', controllers, ...
             'XTickLabelRotation', 20, ...
             'XLim', [0.5, n_ctrl + 0.5]);
    ylabel(ax3, 'Mean TV (aggregate)', 'Interpreter', 'latex', 'FontSize', 12);
    title(ax3, 'Total variation: effect of encoder noise (no step)', ...
          'Interpreter', 'latex', 'FontSize', 11);
    legend(ax3, {'No noise', 'Encoder noise'}, ...
           'Location', 'northwest', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);
    text(ax3, 0.02, 0.95, '(c)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    exportgraphics(fig, fullfile(folder, 'Fig_Noise_Effect.pdf'), ...
                   'ContentType', 'image', 'Resolution', 300);
    fprintf('  Noise effect exported.\n');
end

% ========================================================================
function plot_lambda_noise_effect(log_clean, log_noisy, folder)
    fig = figure('Name', 'Lambda: Noise Effect', ...
                 'Position', [150, 100, 900, 600]);
    colors = [0 0.4470 0.7410; 0.8500 0.3250 0.0980; ...
              0.4660 0.6740 0.1880; 0.4940 0.1840 0.5560];

    ax1 = subplot(2,1,1); hold on; grid on; box on;
    for i = 1:4
        plot(ax1, log_clean.t, log_clean.lambda(:,i), '-', ...
             'Color', colors(i,:), 'LineWidth', 1.5, ...
             'DisplayName', sprintf('$\\lambda_%d$ (no noise)', i));
        plot(ax1, log_noisy.t, log_noisy.lambda(:,i), '--', ...
             'Color', colors(i,:), 'LineWidth', 1.2, ...
             'HandleVisibility', 'off');
    end
    xlabel(ax1, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax1, '$\lambda(t)$', 'Interpreter', 'latex', 'FontSize', 12);
    title(ax1, 'Adaptive slope: solid = no noise, dashed = encoder noise', ...
          'Interpreter', 'latex', 'FontSize', 11);
    legend(ax1, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);
    text(ax1, 0.02, 0.95, '(a)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    ax2 = subplot(2,1,2); hold on; grid on; box on;
    mean_clean = mean(log_clean.lambda, 2);
    mean_noisy = mean(log_noisy.lambda, 2);
    plot(ax2, log_clean.t, mean_clean, '-', 'Color', colors(1,:), ...
         'LineWidth', 1.8, 'DisplayName', 'Mean $\lambda$ (no noise)');
    plot(ax2, log_noisy.t, mean_noisy, '--', 'Color', colors(2,:), ...
         'LineWidth', 1.8, 'DisplayName', 'Mean $\lambda$ (encoder noise)');
    xlabel(ax2, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax2, '$\bar{\lambda}(t) = \frac{1}{4}\sum_i \lambda_i(t)$', ...
           'Interpreter', 'latex', 'FontSize', 12);
    title(ax2, 'Mean slope: does the fuzzy rule base behave as predicted?', ...
          'Interpreter', 'latex', 'FontSize', 11);
    legend(ax2, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);
    text(ax2, 0.02, 0.95, '(b)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    exportgraphics(fig, fullfile(folder, 'Fig_Lambda_Noise_Effect.pdf'), ...
                   'ContentType', 'image', 'Resolution', 300);
    fprintf('  Lambda-noise effect exported.\n');
    fprintf('    mean lambda(end) clean = %.4f\n', mean_clean(end));
    fprintf('    mean lambda(end) noisy = %.4f\n', mean_noisy(end));
    fprintf('    delta (noisy - clean)  = %+.4f\n', ...
            mean_noisy(end) - mean_clean(end));
end

% ========================================================================
function plot_chattering_metrics(mc, controllers, colors, folder)
    fig = figure('Name', 'Chattering Metrics', ...
                 'Position', [250, 50, 1000, 400]);
    num_ctrl = length(controllers);
    num_joints = 4;

    TV_mean  = zeros(num_joints, num_ctrl);  TV_std  = zeros(num_joints, num_ctrl);
    HFE_mean = zeros(num_joints, num_ctrl);  HFE_std = zeros(num_joints, num_ctrl);
    for c = 1:num_ctrl
        m = mc.(strrep(controllers{c}, '-', '_'));
        TV_mean(:,c)  = m.TV_mean';   TV_std(:,c)  = m.TV_std';
        HFE_mean(:,c) = m.HFE_mean';  HFE_std(:,c) = m.HFE_std';
    end

    ax1 = subplot(1,2,1); hold on; grid on; box on;
    b1 = bar(ax1, TV_mean, 'grouped');
    for c = 1:num_ctrl
        b1(c).FaceColor = colors{c};  b1(c).EdgeColor = 'none';
    end
    set(ax1, 'XTickLabel', {'J1','J2','J3','J4'});
    ylabel(ax1, 'Total Variation (TV)', 'Interpreter', 'latex', 'FontSize', 12);
    legend(ax1, controllers, 'Location', 'northwest', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 8);
    text(ax1, 0.02, 0.95, '(a)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    ax2 = subplot(1,2,2); hold on; grid on; box on;
    b2 = bar(ax2, HFE_mean, 'grouped');
    for c = 1:num_ctrl
        b2(c).FaceColor = colors{c};  b2(c).EdgeColor = 'none';
    end
    set(ax2, 'XTickLabel', {'J1','J2','J3','J4'});
    ylabel(ax2, 'High-Frequency Energy (HFE)', ...
           'Interpreter', 'latex', 'FontSize', 12);
    legend(ax2, controllers, 'Location', 'northwest', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 8);
    text(ax2, 0.02, 0.95, '(b)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    exportgraphics(fig, fullfile(folder, 'Fig_Chattering_Metrics.pdf'), ...
                   'ContentType', 'vector');
    fprintf('  Chattering metrics exported.\n');
end

% ========================================================================
function plot_mc_bars(mc, controllers, colors, folder, n_seeds)
    fig = figure('Name', 'Monte Carlo RMSE', ...
                 'Position', [300, 100, 1100, 450]);
    n_ctrl = length(controllers); n_j = 4;

    RMSE_mean = zeros(n_j, n_ctrl);  RMSE_std = zeros(n_j, n_ctrl);
    for c = 1:n_ctrl
        m = mc.(strrep(controllers{c}, '-', '_'));
        RMSE_mean(:,c) = m.rmse_mean';  RMSE_std(:,c) = m.rmse_std';
    end

    ax = axes(fig); hold on; grid on; box on;
    b = bar(ax, RMSE_mean, 'grouped');
    for c = 1:n_ctrl
        b(c).FaceColor = colors{c};  b(c).EdgeColor = 'none';
    end

    [ngroups, nbars] = size(RMSE_mean);
    xpos = zeros(ngroups, nbars);
    for c = 1:nbars
        xpos(:,c) = b(c).XEndPoints';
    end
    errorbar(ax, xpos(:), RMSE_mean(:), RMSE_std(:), 'k.', 'LineWidth', 0.8);

    set(ax, 'XTick', 1:n_j, ...
            'XTickLabel', {'J1','J2','J3','J4'}, ...
            'XLim', [0.5, n_j + 0.5]);

    ylabel(ax, 'RMSE [rad]', 'Interpreter', 'latex', 'FontSize', 12);
    legend(ax, controllers, 'Location', 'northwest', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 8);
    title(ax, sprintf('Monte Carlo RMSE (N=%d, mean $\\pm$ std)', n_seeds), ...
          'Interpreter', 'latex', 'FontSize', 11);

    exportgraphics(fig, fullfile(folder, 'Fig_MonteCarlo_RMSE.pdf'), ...
                   'ContentType', 'image', 'Resolution', 300);
    fprintf('  Monte Carlo RMSE exported.\n');
end

% ========================================================================
function plot_torque_spectrum(logs, controllers, P, colors, folder)
    fig = figure('Name', 'Torque Spectrum', ...
                 'Position', [150, 150, 800, 500]);
    ax1 = axes(fig); hold on; grid on; box on;

    fs = 1/P.Ts;

    for c = 1:length(controllers)
        l = logs.(strrep(controllers{c}, '-', '_'));
        tau_j1 = l.tau(:,1);
        L = length(tau_j1);
        nfft = 2^nextpow2(L);
        Y  = fft(tau_j1 - mean(tau_j1), nfft);
        P2 = abs(Y/nfft).^2;
        P1 = P2(1:nfft/2+1);
        P1(2:end-1) = 2*P1(2:end-1);
        f = fs * (0:(nfft/2)) / nfft;
        idx = f >= 10 & f <= 100;
        semilogy(ax1, f(idx), P1(idx), 'Color', colors{c}, ...
                 'LineWidth', 1.5, 'DisplayName', controllers{c});
    end

    xline(ax1, 50, 'k--', 'LineWidth', 1.2, 'DisplayName', '$f_c = 50$ Hz');
    xlabel(ax1, 'Frequency [Hz]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax1, 'PSD $|\tau_1(f)|^2$', 'Interpreter', 'latex', 'FontSize', 12);
    legend(ax1, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 8);

    exportgraphics(fig, fullfile(folder, 'Fig_Torque_Spectrum.pdf'), ...
                   'ContentType', 'image', 'Resolution', 300);
    fprintf('  Torque spectrum exported.\n');
end

% ========================================================================
function plot_bits_sweep(logs_bits, bits_sweep, folder)
    fig = figure('Name', 'Encoder Resolution Sweep', ...
                 'Position', [200, 100, 900, 500]);

    n_bits = length(bits_sweep);
    TV_mean   = zeros(1, n_bits);
    HFE_mean  = zeros(1, n_bits);
    RMSE_mean = zeros(1, n_bits);

    for b = 1:n_bits
        key = sprintf('bits_%d', bits_sweep(b));
        l = logs_bits.(key);
        TV_mean(b)   = mean(l.TV);
        HFE_mean(b)  = mean(l.HFE);
        RMSE_mean(b) = mean(l.rmse);
    end

    ax1 = subplot(1,3,1); hold on; grid on; box on;
    plot(ax1, bits_sweep, TV_mean, 'o-', 'LineWidth', 2, 'MarkerSize', 8, ...
         'Color', [0 0.4470 0.7410]);
    xlabel(ax1, 'Encoder bits', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax1, 'Mean TV', 'Interpreter', 'latex', 'FontSize', 12);
    title(ax1, 'Total variation', 'Interpreter', 'latex', 'FontSize', 11);
    set(ax1, 'XTick', bits_sweep);
    text(ax1, 0.05, 0.92, '(a)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    ax2 = subplot(1,3,2); hold on; grid on; box on;
    plot(ax2, bits_sweep, HFE_mean, 's-', 'LineWidth', 2, 'MarkerSize', 8, ...
         'Color', [0.8500 0.3250 0.0980]);
    xlabel(ax2, 'Encoder bits', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax2, 'Mean HFE', 'Interpreter', 'latex', 'FontSize', 12);
    title(ax2, 'High-frequency energy', 'Interpreter', 'latex', 'FontSize', 11);
    set(ax2, 'XTick', bits_sweep);
    text(ax2, 0.05, 0.92, '(b)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    ax3 = subplot(1,3,3); hold on; grid on; box on;
    plot(ax3, bits_sweep, RMSE_mean, '^-', 'LineWidth', 2, 'MarkerSize', 8, ...
         'Color', [0.4660 0.6740 0.1880]);
    xlabel(ax3, 'Encoder bits', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax3, 'Mean RMSE [rad]', 'Interpreter', 'latex', 'FontSize', 12);
    title(ax3, 'Tracking error', 'Interpreter', 'latex', 'FontSize', 11);
    set(ax3, 'XTick', bits_sweep);
    text(ax3, 0.05, 0.92, '(c)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    exportgraphics(fig, fullfile(folder, 'Fig_Bits_Sweep.pdf'), ...
                   'ContentType', 'image', 'Resolution', 300);
    fprintf('  Encoder resolution sweep exported.\n');
end

% ========================================================================
function plot_current_effect(logs_current, controllers, colors, P, folder)
    fig = figure('Name', 'Ocean Current Effect', ...
                 'Position', [50, 50, 1300, 900]);

    t1 = P.current_window(1);
    t2 = P.current_window(2);

    ax1 = subplot(3,1,1); hold on; grid on; box on;
    for c = 1:length(controllers)
        l = logs_current.(strrep(controllers{c}, '-', '_'));
        e_norm = sqrt(sum(l.e.^2, 2));
        plot(ax1, l.t, e_norm, 'Color', colors{c}, 'LineWidth', 1.4, ...
             'DisplayName', controllers{c});
    end
    xline(ax1, t1, 'k--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xline(ax1, t2, 'k--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xlabel(ax1, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax1, '$\|e(t)\|$ [rad]', 'Interpreter', 'latex', 'FontSize', 12);
    title(ax1, sprintf('Tracking error norm: current pulse in [%.1f, %.1f] s', t1, t2), ...
          'Interpreter', 'latex', 'FontSize', 11);
    legend(ax1, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 8);
    text(ax1, 0.02, 0.95, '(a)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    ax2 = subplot(3,1,2); hold on; grid on; box on;
    l = logs_current.FSMC_ESO;
    plot(ax2, l.t, l.d_total(:,1), 'k-', 'LineWidth', 1.5, ...
         'DisplayName', 'True $d_1(t)$');
    plot(ax2, l.t, l.x3(:,1), '--', 'Color', colors{6}, ...
         'LineWidth', 1.5, 'DisplayName', '$\hat{x}_{3,1}(t)$ (FSMC-ESO)');
    xline(ax2, t1, 'k--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xline(ax2, t2, 'k--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    xlabel(ax2, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax2, 'Magnitude', 'Interpreter', 'latex', 'FontSize', 12);
    title(ax2, 'ESO on Joint 1: disturbance estimate catches the current pulse', ...
          'Interpreter', 'latex', 'FontSize', 11);
    legend(ax2, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);
    text(ax2, 0.02, 0.95, '(b)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    ax3 = subplot(3,1,3); hold on; grid on; box on;
    n_ctrl = length(controllers);
    rmse_mat = zeros(n_ctrl, 3);
    for c = 1:n_ctrl
        l = logs_current.(strrep(controllers{c}, '-', '_'));
        rmse_mat(c,1) = mean(l.rmse_pre_current);
        rmse_mat(c,2) = mean(l.rmse_window);
        rmse_mat(c,3) = mean(l.rmse_post_current);
    end
    b = bar(ax3, rmse_mat, 'grouped');
    b(1).FaceColor = [0.5 0.5 0.5];
    b(2).FaceColor = [0.85 0.33 0.10];
    b(3).FaceColor = [0.3 0.6 0.3];

    set(ax3, 'XTick', 1:n_ctrl, ...
             'XTickLabel', controllers, ...
             'XTickLabelRotation', 20, ...
             'XLim', [0.5, n_ctrl + 0.5]);

    ylabel(ax3, 'Mean RMSE [rad]', 'Interpreter', 'latex', 'FontSize', 12);
    title(ax3, 'RMSE before / during / after the current pulse', ...
          'Interpreter', 'latex', 'FontSize', 11);
    legend(ax3, {'Pre-window', 'During pulse', 'Post-window'}, ...
           'Location', 'northwest', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);
    text(ax3, 0.02, 0.95, '(c)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    exportgraphics(fig, fullfile(folder, 'Fig_Current_Effect.pdf'), ...
                   'ContentType', 'image', 'Resolution', 300);
    fprintf('  Current effect exported.\n');
end

% ========================================================================
function plot_current_torques(logs_current, controllers, colors, P, folder)
    t1 = P.current_window(1);
    t2 = P.current_window(2);
    tau_max = P.tau_max;

    fig = figure('Name', 'Torques under Current', ...
                 'Position', [50, 50, 1200, 900]);

    for i = 1:4
        ax = subplot(2, 2, i); hold on; grid on; box on;

        yl = [min(-tau_max(i), -1.2*tau_max(i)), max(tau_max(i), 1.2*tau_max(i))];
        patch(ax, [t1 t2 t2 t1], [yl(1) yl(1) yl(2) yl(2)], ...
              [1 0.9 0.6], 'EdgeColor', 'none', 'FaceAlpha', 0.5, ...
              'HandleVisibility', 'off');

        for c = 1:length(controllers)
            l = logs_current.(strrep(controllers{c}, '-', '_'));
            plot(ax, l.t, l.tau(:,i), 'Color', colors{c}, ...
                 'LineWidth', 1.3, 'DisplayName', controllers{c});
        end

        yline(ax,  tau_max(i), 'r--', 'LineWidth', 1.5, 'HandleVisibility', 'off');
        yline(ax, -tau_max(i), 'r--', 'LineWidth', 1.5, 'HandleVisibility', 'off');

        xlabel(ax, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 11);
        ylabel(ax, sprintf('$\\tau_%d(t)$ [N$\\cdot$m]', i), ...
               'Interpreter', 'latex', 'FontSize', 11);
        title(ax, sprintf('Joint %d: $\\tau_{\\max,%d}=%.1f$ N$\\cdot$m', ...
                          i, i, tau_max(i)), ...
              'Interpreter', 'latex', 'FontSize', 11);
        ylim(ax, yl);

        text(ax, 0.02, 0.95, sprintf('(%c)', 'a'+i-1), ...
             'Units', 'normalized', 'FontSize', 12, 'FontWeight', 'bold', ...
             'EdgeColor', [0.3 0.3 0.3], 'BackgroundColor', [1 1 1], ...
             'Margin', 4);

        if i == 1
            legend(ax, 'Location', 'southeast', 'Box', 'on', ...
                   'Interpreter', 'latex', 'FontSize', 7);
        end
    end

    exportgraphics(fig, fullfile(folder, 'Fig_Current_Torques.pdf'), ...
                   'ContentType', 'image', 'Resolution', 300);
    fprintf('  Current torques exported.\n');
end

% ========================================================================
function plot_fuzzy_mfs(folder)
    fig = figure('Name', 'Fuzzy MFs', 'Position', [100, 100, 800, 600]);

    x1 = linspace(0, 1.2, 200);
    x2 = linspace(-1.2, 1.2, 200);

    sigma = 0.18;
    S = exp(-(x1-0.0).^2 / (2*sigma^2));
    M = exp(-(x1-0.5).^2 / (2*sigma^2));
    L = exp(-(x1-1.0).^2 / (2*sigma^2));

    ax1 = subplot(2,2,1); hold on; grid on; box on;
    plot(ax1, x1, S, 'LineWidth', 2, 'DisplayName', 'Small');
    plot(ax1, x1, M, 'LineWidth', 2, 'DisplayName', 'Medium');
    plot(ax1, x1, L, 'LineWidth', 2, 'DisplayName', 'Large');
    title(ax1, '$|s|$ (normalized)', 'Interpreter', 'latex', 'FontSize', 12);
    xlabel(ax1, '$|s|/0.05$', 'Interpreter', 'latex');
    ylabel(ax1, 'Membership', 'Interpreter', 'latex');
    legend(ax1, 'Location', 'northwest', 'Box', 'on');
    text(ax1, 0.02, 0.95, '(a)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    ax2 = subplot(2,2,2); hold on; grid on; box on;
    plot(ax2, x1, S, 'LineWidth', 2, 'DisplayName', 'Small');
    plot(ax2, x1, M, 'LineWidth', 2, 'DisplayName', 'Medium');
    plot(ax2, x1, L, 'LineWidth', 2, 'DisplayName', 'Large');
    title(ax2, '$|\hat{x}_3|$ (normalized)', 'Interpreter', 'latex', 'FontSize', 12);
    xlabel(ax2, '$|\hat{x}_3|/15$', 'Interpreter', 'latex');
    ylabel(ax2, 'Membership', 'Interpreter', 'latex');
    legend(ax2, 'Location', 'northwest', 'Box', 'on');
    text(ax2, 0.02, 0.95, '(b)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    sigma2 = 0.28;
    N = exp(-(x2+1.0).^2 / (2*sigma2^2));
    Z = exp(-(x2-0.0).^2 / (2*sigma2^2));
    Pp= exp(-(x2-1.0).^2 / (2*sigma2^2));

    ax3 = subplot(2,2,3); hold on; grid on; box on;
    plot(ax3, x2, N,  'LineWidth', 2, 'DisplayName', 'Negative');
    plot(ax3, x2, Z,  'LineWidth', 2, 'DisplayName', 'Zero');
    plot(ax3, x2, Pp, 'LineWidth', 2, 'DisplayName', 'Positive');
    title(ax3, '$\dot{s}$ (normalized)', 'Interpreter', 'latex', 'FontSize', 12);
    xlabel(ax3, '$\dot{s}/30$', 'Interpreter', 'latex');
    ylabel(ax3, 'Membership', 'Interpreter', 'latex');
    legend(ax3, 'Location', 'northwest', 'Box', 'on');
    text(ax3, 0.02, 0.95, '(c)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    x3 = -2:2;
    ax4 = subplot(2,2,4); hold on; grid on; box on;
    stem(ax4, x3, ones(1,5), 'filled', 'LineWidth', 2, 'MarkerSize', 6);
    title(ax4, '$\Delta\lambda$', 'Interpreter', 'latex', 'FontSize', 12);
    xlabel(ax4, '$\Delta\lambda$', 'Interpreter', 'latex');
    ylabel(ax4, 'Membership', 'Interpreter', 'latex');
    ylim(ax4, [0 1.2]);
    text(ax4, 0.02, 0.95, '(d)', 'Units', 'normalized', 'FontSize', 12, ...
         'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
         'BackgroundColor', [1 1 1], 'Margin', 4);

    exportgraphics(fig, fullfile(folder, 'Fig_Fuzzy_MFs.pdf'), ...
                   'ContentType', 'vector');
    fprintf('  Fuzzy MFs exported.\n');
end

% ========================================================================
function plot_fuzzy_surface(folder)
    fig = figure('Name', 'Fuzzy Control Surface', ...
                 'Position', [100, 100, 1400, 450]);

    s_range  = linspace(0, 2, 40);
    x3_range = linspace(0, 5, 40);
    [S_grid, X3_grid] = meshgrid(s_range, x3_range);

    sd_cases = [-1, 0, 1];
    titles = {'$\dot{s} = -1$ (approaching)', ...
              '$\dot{s} = 0$ (nominal)', ...
              '$\dot{s} = +1$ (moving away)'};
    panel_ids = {'(a)', '(b)', '(c)'};

    for i = 1:3
        sd_val = sd_cases(i);
        Z_grid = zeros(size(S_grid));
        for j = 1:numel(S_grid)
            Z_grid(j) = fuzzy_system(S_grid(j), X3_grid(j), sd_val);
        end
        ax = subplot(1, 3, i); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
        view(ax, 3);
        surf(ax, S_grid, X3_grid, Z_grid, 'EdgeColor', 'none', 'FaceAlpha', 0.9);
        camlight(ax); lighting(ax, 'phong'); colormap(ax, 'jet');
        xlabel(ax, '$|s|$', 'Interpreter', 'latex', 'FontSize', 13);
        ylabel(ax, '$|\hat{x}_3|$', 'Interpreter', 'latex', 'FontSize', 13);
        zlabel(ax, '$\Delta\lambda$', 'Interpreter', 'latex', 'FontSize', 13);
        title(ax, titles{i}, 'Interpreter', 'latex', 'FontSize', 13);
        zlim(ax, [-1.5 1.5]);
        text(ax, 0.02, 0.95, panel_ids{i}, 'Units', 'normalized', 'FontSize', 12, ...
             'FontWeight', 'bold', 'EdgeColor', [0.3 0.3 0.3], ...
             'BackgroundColor', [1 1 1], 'Margin', 4);
    end

    exportgraphics(fig, fullfile(folder, 'Fig_Fuzzy_Surface.pdf'), ...
                   'ContentType', 'vector');
    fprintf('  Fuzzy surface exported.\n');
end

% ========================================================================
function plot_k2_adaptation(log_f, folder)
    fig = figure('Name', 'AF-SMC K2 adaptation', ...
                 'Position', [200, 100, 800, 400]);
    colors = [0 0.4470 0.7410; 0.8500 0.3250 0.0980; ...
              0.4660 0.6740 0.1880; 0.4940 0.1840 0.5560];

    ax1 = axes(fig); hold on; grid on; box on;
    for i = 1:4
        plot(ax1, log_f.t, log_f.k2_adapt(:,i), 'Color', colors(i,:), ...
             'LineWidth', 1.5, 'DisplayName', sprintf('$K_{2,%d}(t)$', i));
    end
    xlabel(ax1, '$t$ [s]', 'Interpreter', 'latex', 'FontSize', 12);
    ylabel(ax1, '$K_2(t)$', 'Interpreter', 'latex', 'FontSize', 12);
    title(ax1, 'AF-SMC [49]: adaptive switching gain', ...
          'Interpreter', 'latex', 'FontSize', 11);
    legend(ax1, 'Location', 'northeast', 'Box', 'on', ...
           'Interpreter', 'latex', 'FontSize', 9);

    exportgraphics(fig, fullfile(folder, 'Fig_K2_Adaptation.pdf'), ...
                   'ContentType', 'image', 'Resolution', 300);
    fprintf('  K2 adaptation exported.\n');
end
