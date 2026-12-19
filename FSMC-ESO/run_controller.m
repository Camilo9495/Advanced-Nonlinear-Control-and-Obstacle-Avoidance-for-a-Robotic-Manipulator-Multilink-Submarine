function log = run_controller(ctrl_type, P, seed, add_noise)
%% RUN_CONTROLLER - Single simulation for one controller.

    rng(seed);
    Ts = P.Ts;  N = round(P.t_end / Ts);  n = P.n;

    if size(P.tau_max, 1) == 1 && size(P.tau_max, 2) > 1
        P.tau_max = P.tau_max(:);
    end

    q               = P.q0;
    qd              = P.qd0;
    x_hat           = zeros(3*n, 1);
    lambda          = P.lambda0;
    s_prev          = zeros(n, 1);
    v_stw           = zeros(n, 1);
    q_meas_prev     = q;
    qd_filt_1       = qd;
    qd_filt_2       = qd;
    Lambda_dot_filt = zeros(n, 1);
    s_dot_filt      = zeros(n, 1);

    x_hat(1:n)       = q;
    x_hat(n+1:2*n)   = qd;
    x_hat(2*n+1:3*n) = zeros(n, 1);

    log.t          = zeros(N, 1);
    log.q          = zeros(N, n);
    log.q_des      = zeros(N, n);
    log.qd_actual  = zeros(N, n);
    log.qd_meas    = zeros(N, n);
    log.qd_des     = zeros(N, n);
    log.e          = zeros(N, n);
    log.tau        = zeros(N, n);
    log.d_ext      = zeros(N, n);
    log.d_total    = zeros(N, n);
    log.x3         = zeros(N, n);
    log.s          = zeros(N, n);
    log.s_dot      = zeros(N, n);
    log.s_dot_filt = zeros(N, n);
    log.lambda     = zeros(N, n);
    log.d_lambda   = zeros(N, n);
    log.k2_adapt   = zeros(N, n);
    log.tau_sat    = zeros(N, n);
    log.current_active = zeros(N, 1);

    q_lsb  = P.q_range / 2^P.encoder_bits;
    a_filt = Ts / (P.vel_filter_tau + Ts);
    a_sd   = Ts / (P.sd_filter_tau + Ts);

    alpha_lambda = P.alpha_lambda;
    use_eso      = ismember(ctrl_type, {'SMC-ESO', 'FSMC-ESO'});

    for k = 1:N
        t = k * Ts;

        w = 1.5;
        q_des   = [0.5*(1-cos(w*t)); 0.5*(1-cos(w*t)); ...
                   0.3*(1-cos(w*t)); 0.3*(1-cos(w*t))];
        qd_des  = [0.5*w*sin(w*t);   0.5*w*sin(w*t);   ...
                   0.3*w*sin(w*t);   0.3*w*sin(w*t)];
        qdd_des = [0.5*w^2*cos(w*t); 0.5*w^2*cos(w*t); ...
                   0.3*w^2*cos(w*t); 0.3*w^2*cos(w*t)];

        if add_noise
            q_meas = q + q_lsb * (rand(n,1) - 0.5);
        else
            q_meas = q;
        end
        qd_raw      = (q_meas - q_meas_prev) / Ts;
        qd_filt_1   = (1 - a_filt) * qd_filt_1 + a_filt * qd_raw;
        qd_filt_2   = (1 - a_filt) * qd_filt_2 + a_filt * qd_filt_1;
        qd_meas     = qd_filt_2;
        q_meas_prev = q_meas;

        e          = q_des  - q_meas;
        ed         = qd_des - qd_meas;
        s          = ed + lambda .* e;
        s_dot_raw  = (s - s_prev) / Ts;
        s_dot_filt = (1 - a_sd) * s_dot_filt + a_sd * s_dot_raw;

        current_active = P.current_enabled && ...
                         t >= P.current_window(1) && ...
                         t <= P.current_window(2);
        if current_active
            P.qd_current = P.current_magnitude;
        else
            P.qd_current = zeros(n, 1);
        end

        d_lambda = zeros(n, 1);
        k2_adapt = P.k2;

        if strcmp(ctrl_type, 'FSMC-ESO')
            for i = 1:n
                d_lambda(i) = fuzzy_system(s(i), x_hat(2*n+i), s_dot_filt(i));
            end
            lambda = lambda + d_lambda * Ts;
            lambda = max(min(lambda, P.lambda_max), P.lambda_min);

            Lambda_dot_filt = alpha_lambda * d_lambda ...
                              + (1 - alpha_lambda) * Lambda_dot_filt;

        elseif strcmp(ctrl_type, 'AF-SMC')
            lambda = P.lambda0;
            for i = 1:n
                k2_adapt(i) = fuzzy_adaptive_smc(s(i), P.k2(i));
            end
        end
        Lambda_dot = Lambda_dot_filt;

        [M_hat, C_hat, G_hat, F_hat, tau_h_hat] = ...
            dynamics(q_meas, qd_meas, P, P.uncertainty_factor);
        M_inv_hat = inv(M_hat);
        tau_ff    = C_hat*qd_meas + G_hat + F_hat + tau_h_hat;

        sig_s_gamma = abs(s).^P.gamma .* (s ./ (abs(s) + P.phi_s));

        if use_eso
            x3_hat = x_hat(2*n+1:3*n);
        else
            x3_hat = zeros(n, 1);
        end

        switch ctrl_type
            case 'SMC'
                tau_acc = M_hat * (qdd_des + lambda.*ed ...
                                   + P.k1.*s + P.k2.*sig_s_gamma);

            case 'BL-SMC'
                sat_s   = max(min(s/P.phi_bl, 1), -1);
                tau_acc = M_hat * (qdd_des + lambda.*ed ...
                                   + P.k1.*s + P.k2.*sat_s);

            case 'STW'
                sat_stw = max(min(s/P.phi_stw, 1), -1);
                u_stw   = P.k1_stw .* sqrt(abs(s)) .* sat_stw - v_stw;
                v_stw   = v_stw - Ts * P.k2_stw .* sat_stw;
                tau_acc = M_hat * (qdd_des + lambda.*ed + u_stw);

            case 'AF-SMC'
                tau_acc = M_hat * (qdd_des + lambda.*ed ...
                                   + P.k1.*s + k2_adapt.*sig_s_gamma);

            case 'SMC-ESO'
                tau_acc = M_hat * (qdd_des + lambda.*ed ...
                                   + P.k1.*s + P.k2.*sig_s_gamma - x3_hat);

            case 'FSMC-ESO'
                tau_acc = M_hat * (qdd_des + lambda.*ed + Lambda_dot.*e ...
                                   + P.k1.*s + P.k2.*sig_s_gamma - x3_hat);
        end

        tau_raw  = tau_acc + tau_ff;
        tau      = max(min(tau_raw, P.tau_max), -P.tau_max);
        sat_flag = double(abs(tau_raw) > P.tau_max);

        if use_eso
            e1       = q_meas - x_hat(1:n);
            residual = tau - C_hat*x_hat(n+1:2*n) - G_hat - F_hat - tau_h_hat;
            x1h_dot  = x_hat(n+1:2*n)     + 3 * P.wo * e1;
            x2h_dot  = x_hat(2*n+1:3*n)   + M_inv_hat * residual ...
                       + 3 * (P.wo^2) * e1;
            x3h_dot  = (P.wo^3) * e1;
            x_hat(1:n)       = x_hat(1:n)       + x1h_dot * Ts;
            x_hat(n+1:2*n)   = x_hat(n+1:2*n)   + x2h_dot * Ts;
            x_hat(2*n+1:3*n) = x_hat(2*n+1:3*n) + x3h_dot * Ts;
        end

        [M_real, C_real, G_real, F_real, tau_h_real] = ...
            dynamics(q, qd, P, 1.0);
        M_inv_real = inv(M_real);

        if P.apply_step && t >= P.t_step
            dc_step = P.dist_dc_step;
        else
            dc_step = 0;
        end
        d_ext = P.dist_amp_pre * sin(2*pi*P.dist_freq*t) + dc_step ...
                + P.dist_noise_std * randn(n, 1);

        qdd = M_inv_real * (tau - C_real*qd - G_real - F_real - tau_h_real) ...
              + d_ext;
        d_total = qdd - M_inv_hat * (tau - C_hat*qd_meas ...
                                     - G_hat - F_hat - tau_h_hat);

        q  = q  + qd * Ts;
        qd = qd + qdd * Ts;

        log.t(k)           = t;
        log.q(k,:)         = q';
        log.q_des(k,:)     = q_des';
        log.qd_actual(k,:) = qd';
        log.qd_meas(k,:)   = qd_meas';
        log.qd_des(k,:)    = qd_des';
        log.e(k,:)         = (q_des - q)';
        log.tau(k,:)       = tau';
        log.tau_sat(k,:)   = sat_flag';
        log.d_ext(k,:)     = d_ext';
        log.d_total(k,:)   = d_total';
        log.x3(k,:)        = x3_hat';
        log.s(k,:)         = s';
        log.s_dot(k,:)     = s_dot_raw';
        log.s_dot_filt(k,:)= s_dot_filt';
        log.lambda(k,:)    = lambda';
        log.d_lambda(k,:)  = d_lambda';
        log.k2_adapt(k,:)  = k2_adapt';
        log.current_active(k) = double(current_active);
        s_prev = s;
    end

    idx_pre  = log.t >= 3.0 & log.t < P.t_step - 0.1;
    idx_post = log.t >= P.t_step + 1.0 & log.t < P.t_step + 3.0;
    idx_all  = log.t >= P.t_end - 2;

    log.rmse_pre  = sqrt(mean(log.e(idx_pre, :).^2, 1));
    log.rmse_post = sqrt(mean(log.e(idx_post,:).^2, 1));
    log.rmse      = sqrt(mean(log.e(idx_all, :).^2, 1));

    log.TV_pre  = sum(abs(diff(log.tau(idx_pre, :))), 1);
    log.TV_post = sum(abs(diff(log.tau(idx_post,:))), 1);
    log.TV      = sum(abs(diff(log.tau)), 1);

    log.HFE = zeros(1, n);
    fs  = 1/Ts;
    f_c = 50;
    for i = 1:n
        log.HFE(i) = compute_HFE(log.tau(:,i), fs, f_c);
    end

    log.tau_rms   = sqrt(mean(log.tau.^2, 1));
    log.tau_peak  = max(abs(log.tau), [], 1);
    log.tau_L2    = sqrt(sum(log.tau(:).^2) * Ts);
    log.sat_count = sum(log.tau_sat, 1);
    log.s_dot_max = max(abs(log.s_dot), [], 'all');
    log.lambda_pre  = log.lambda(find(log.t >= P.t_step - 0.1, 1) - 1, :);
    log.lambda_post = log.lambda(end, :);

    if P.current_enabled
        t1 = P.current_window(1);
        t2 = P.current_window(2);
        idx_pre_cur   = log.t >= t1 - 1.0 & log.t < t1;
        idx_win_cur   = log.t >= t1 & log.t <= t2;
        idx_post_cur  = log.t > t2 & log.t <= t2 + 1.0;

        log.rmse_pre_current  = sqrt(mean(log.e(idx_pre_cur, :).^2, 1));
        log.rmse_window       = sqrt(mean(log.e(idx_win_cur, :).^2, 1));
        log.rmse_post_current = sqrt(mean(log.e(idx_post_cur,:).^2, 1));
        log.tau_peak_window   = max(abs(log.tau(idx_win_cur, :)), [], 1);
        log.sat_count_window  = sum(log.tau_sat(idx_win_cur, :), 1);
        log.x3_peak_window    = max(abs(log.x3(idx_win_cur, :)), [], 1);
        log.d_total_peak_window = max(abs(log.d_total(idx_win_cur, :)), [], 1);
    else
        log.rmse_pre_current  = NaN(1, n);
        log.rmse_window       = NaN(1, n);
        log.rmse_post_current = NaN(1, n);
        log.tau_peak_window   = NaN(1, n);
        log.sat_count_window  = NaN(1, n);
        log.x3_peak_window    = NaN(1, n);
        log.d_total_peak_window = NaN(1, n);
    end
end
