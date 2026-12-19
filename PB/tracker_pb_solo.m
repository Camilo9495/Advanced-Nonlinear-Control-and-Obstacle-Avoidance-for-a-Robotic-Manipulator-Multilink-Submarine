function TR = tracker_pb_solo(D)
TR.D = D;
TR.ctc     = @tr_ctc;
TR.blsmc   = @tr_blsmc;
TR.stsmc   = @tr_stsmc;
TR.fsmceso = @tr_fsmceso;
TR.sat     = @tr_sat;
end

function tau = tr_ctc(q, q_dot, q_r, q_r_dot, q_r_ddot, p, h, b, tr, D)
e     = q_r(:) - q(:);
e_dot = q_r_dot(:) - q_dot(:);
M_hat = D.M_rigid(q,p) + D.M_added([],h);
C_hat = D.C(q, q_dot, p, D.M_rigid(q,p));
G_hat = D.G(q, p, b);
F_hat = D.F(q_dot, p);
v = q_r_ddot(:) + tr.K_d(:).*e_dot + tr.K_p(:).*e;
tau = M_hat * v + C_hat*q_dot(:) + G_hat + F_hat;
tau = tr_sat(tau, tr.tau_max);
end

function tau = tr_blsmc(q, q_dot, q_r, q_r_dot, q_r_ddot, p, h, b, tr, D)
e     = q_r(:) - q(:);
e_dot = q_r_dot(:) - q_dot(:);
s     = e_dot + tr.lambda(:).*e;
M_hat = D.M_rigid(q,p) + D.M_added([],h);
C_hat = D.C(q, q_dot, p, D.M_rigid(q,p));
G_hat = D.G(q, p, b);
F_hat = D.F(q_dot, p);
phi = tr.bl_phi;
sat_s = s ./ (abs(s) + phi);
v = q_r_ddot(:) + tr.lambda(:).*e_dot + tr.K1(:).*sat_s;
tau = M_hat * v + C_hat*q_dot(:) + G_hat + F_hat;
tau = tr_sat(tau, tr.tau_max);
end

function tau = tr_stsmc(q, q_dot, q_r, q_r_dot, q_r_ddot, p, h, b, tr, D)
persistent zeta_int
if isempty(zeta_int) || any(size(zeta_int) ~= size(q))
    zeta_int = zeros(size(q));
end
e     = q_r(:) - q(:);
e_dot = q_r_dot(:) - q_dot(:);
s     = e_dot + tr.lambda(:).*e;
M_hat = D.M_rigid(q,p) + D.M_added([],h);
C_hat = D.C(q, q_dot, p, D.M_rigid(q,p));
G_hat = D.G(q, p, b);
F_hat = D.F(q_dot, p);
k1 = tr.st_k1;
k2 = tr.st_k2;
T_s = tr.T_s;
u_st = -k1 * (abs(s).^0.5) .* sign(s) + zeta_int;
zeta_int = zeta_int - k2 * sign(s) * T_s;
v = q_r_ddot(:) + tr.lambda(:).*e_dot + u_st;
tau = M_hat * v + C_hat*q_dot(:) + G_hat + F_hat;
tau = tr_sat(tau, tr.tau_max);
end

function tau = tr_fsmceso(q, q_dot, q_r, q_r_dot, q_r_ddot, p, h, b, tr, D)
persistent x3_hat lambda_hat lambda_dot_f
n = length(q);
if isempty(x3_hat) || length(x3_hat) ~= n
    x3_hat = zeros(n,1);
    lambda_hat = tr.lambda0(:);
    lambda_dot_f = zeros(n,1);
end
e     = q_r(:) - q(:);
e_dot = q_r_dot(:) - q_dot(:);
s     = e_dot + lambda_hat .* e;
M_hat = D.M_rigid(q,p) + D.M_added([],h);
C_hat = D.C(q, q_dot, p, D.M_rigid(q,p));
G_hat = D.G(q, p, b);
F_hat = D.F(q_dot, p);
omega_o = tr.omega_o;
T_s = tr.T_s;
r_eso = M_hat \ (q_r_ddot(:) + tr.K1(:).*s + tr.K2(:).*(abs(s).^tr.gamma).*sign(s) - x3_hat - C_hat*q_dot(:) - G_hat - F_hat);
q_hat = q(:);
x3_hat = x3_hat + T_s * omega_o^3 * (q(:) - q_hat);
x3_hat = max(-50, min(50, x3_hat));
delta_lambda = 0.5 * tanh(-abs(s)) .* (abs(s) > 0.05) * 0.2;
lambda_dot_f = 0.1 * delta_lambda + 0.9 * lambda_dot_f;
lambda_hat = lambda_hat + T_s * lambda_dot_f;
lambda_hat = max(tr.lambda_min, min(tr.lambda_max, lambda_hat));
v = q_r_ddot(:) + lambda_hat.*e_dot + lambda_dot_f.*e ...
    + tr.K1(:).*s + tr.K2(:).*(abs(s).^tr.gamma).*sign(s) - x3_hat;
tau = M_hat * v + C_hat*q_dot(:) + G_hat + F_hat;
tau = tr_sat(tau, tr.tau_max);
end

function tau_sat = tr_sat(tau, tau_max)
tau_sat = max(-tau_max(:), min(tau_max(:), tau(:)));
end
