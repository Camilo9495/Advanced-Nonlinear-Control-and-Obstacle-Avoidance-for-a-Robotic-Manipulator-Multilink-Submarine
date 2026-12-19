function d_lambda = fuzzy_system(s_val, x3_hat_val, s_dot_val)
%% FUZZY_SYSTEM - FLS for adaptive sliding-surface slope.

    % --- Normalization ---
    s_norm  = min(abs(s_val)      / 0.05, 1.0);
    x3_norm = min(abs(x3_hat_val) / 15.0, 1.0);
    sd_norm = max(min(s_dot_val   / 30.0, 1.0), -1.0);

    % --- Gaussian MFs for inputs ---
    sigma = 0.18;
    S = @(x) exp(-(x-0.0).^2 / (2*sigma^2));
    M = @(x) exp(-(x-0.5).^2 / (2*sigma^2));
    L = @(x) exp(-(x-1.0).^2 / (2*sigma^2));

    sigma2 = 0.28;
    N = @(x) exp(-(x+1.0).^2 / (2*sigma2^2));
    Z = @(x) exp(-(x-0.0).^2 / (2*sigma2^2));
    P = @(x) exp(-(x-1.0).^2 / (2*sigma2^2));

    mu_S_s  = S(s_norm);  mu_M_s  = M(s_norm);  mu_L_s  = L(s_norm);
    mu_S_x3 = S(x3_norm); mu_M_x3 = M(x3_norm); mu_L_x3 = L(x3_norm);
    mu_N_sd = N(sd_norm); mu_Z_sd = Z(sd_norm); mu_P_sd = P(sd_norm);

    centroids = [-2, -1, 0, 1, 2];

    rules = [
        3,3,3,5;  3,3,2,4;  3,3,1,4;
        3,2,3,4;  3,2,2,4;  3,2,1,3;
        3,1,3,4;  3,1,2,3;  3,1,1,3;
        2,3,3,4;  2,3,2,4;  2,3,1,4;
        2,2,3,4;  2,2,2,3;  2,2,1,2;
        2,1,3,4;  2,1,2,2;  2,1,1,2;
        1,3,3,3;  1,3,2,3;  1,3,1,2;
        1,2,3,3;  1,2,2,2;  1,2,1,2;
        1,1,3,3;  1,1,2,2;  1,1,1,1
    ];

    num_rules = size(rules, 1);
    firing = zeros(num_rules, 1);
    for r = 1:num_rules
        A1 = rules(r,1); A2 = rules(r,2); A3 = rules(r,3);
        switch A1, case 1, mu1 = mu_S_s;  case 2, mu1 = mu_M_s;  case 3, mu1 = mu_L_s;  end
        switch A2, case 1, mu2 = mu_S_x3; case 2, mu2 = mu_M_x3; case 3, mu2 = mu_L_x3; end
        switch A3, case 1, mu3 = mu_N_sd; case 2, mu3 = mu_Z_sd; case 3, mu3 = mu_P_sd; end
        firing(r) = mu1 * mu2 * mu3;
    end

    num = sum(firing .* centroids(rules(:,4))');
    den = sum(firing);
    if den > 1e-12
        raw_output = num / den;
    else
        raw_output = 0;
    end

    d_lambda = raw_output * 1.0;
end
