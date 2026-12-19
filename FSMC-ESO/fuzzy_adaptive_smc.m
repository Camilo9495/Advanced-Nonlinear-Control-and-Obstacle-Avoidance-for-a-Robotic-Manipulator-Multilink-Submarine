function k2_adapt = fuzzy_adaptive_smc(s_val, k2_base)
%% FUZZY_ADAPTIVE_SMC - Adaptive switching gain for AF-SMC baseline.

    s_norm = min(abs(s_val) / 0.03, 1.0);

    sigma = 0.20;
    mu_S = exp(-(s_norm - 0.0)^2 / (2*sigma^2));
    mu_M = exp(-(s_norm - 0.5)^2 / (2*sigma^2));
    mu_L = exp(-(s_norm - 1.0)^2 / (2*sigma^2));

    factors = [0.5, 1.0, 2.0];
    firing  = [mu_S, mu_M, mu_L];

    num = sum(firing .* factors);
    den = sum(firing);
    if den > 1e-12
        k2_adapt = k2_base * (num / den);
    else
        k2_adapt = k2_base;
    end
end
