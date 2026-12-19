function PL = planner_pb_solo(K, P)
PL.K = K; PL.P = P;
PL.compute_all      = @vo_compute_all;
PL.jerk_filter      = @vo_jerk_filter;
PL.activation_logic = @vo_activation_logic;
PL.hermite          = @vo_hermite;
PL.planner_gain     = @vo_planner_gain;
PL.pseudoinverse    = @vo_pseudoinverse;
end

function [out, plan_state] = vo_compute_all(q_plan, q_0, obstacles, fis, fapf, P, K, plan_state) %#ok<INUSD>
p    = P.robot;
T_s  = P.sim.T_s;
x     = K.forward(q_plan', p);
x_g   = K.forward(P.sim.q_goal, p);
x_0   = K.forward(P.sim.q0, p);
J     = K.jacobian(q_plan', p);
J_dag = J' * (J*J' + fapf.lambda_damp*eye(3))^(-1);
u_goal = x_g - x_0;
u_goal = u_goal / max(norm(u_goal), 1e-6);
u_perp = cross(u_goal, [0; 0; 1]);
u_perp = u_perp / max(norm(u_perp), 1e-6);
num_obs = size(obstacles.pos, 2);
if num_obs > 0
    dir_total = zeros(3,1);
    best_prox = inf;
    side_best = 1;
    for j = 1:num_obs
        rel_j = obstacles.pos(:,j) - x_0;
        proj_j = rel_j' * u_perp;
        rho_j = norm(rel_j);
        w_j = exp(-rho_j / (3*fapf.rho_0));
        if proj_j > 0
            dir_total = dir_total - w_j * u_perp;
        else
            dir_total = dir_total + w_j * u_perp;
        end
        dist_to_path = abs(proj_j);
        if dist_to_path < best_prox
            best_prox = dist_to_path;
            side_best = -sign(proj_j);
            if side_best == 0, side_best = 1; end
        end
    end
    if norm(dir_total) < 0.10
        dir_cart = side_best * u_perp;
    else
        dir_cart = dir_total / norm(dir_total);
    end
else
    dir_cart = u_perp;
end
if isfield(plan_state,'dir_prev') && ~isempty(plan_state.dir_prev)
    cos_ang = dir_cart' * plan_state.dir_prev;
    if cos_ang < cos(30*pi/180)
        dir_cart = 0.3*dir_cart + 0.7*plan_state.dir_prev;
        dir_cart = dir_cart / max(norm(dir_cart), 1e-6);
    end
end
plan_state.dir_prev = dir_cart;
dq_primary = J_dag * dir_cart;
if fapf.pl_use_nullspace
    N_null = eye(4) - J_dag * J;
    q_center = (P.filter.q_max(:) + P.filter.q_min(:)) / 2;
    q_range  = (P.filter.q_max(:) - P.filter.q_min(:)) / 2;
    xi       = (q_plan(:) - q_center) ./ q_range;
    dH_dq    = 2 * xi ./ (q_range.^2);
    dq_secondary = -fapf.k_null * N_null * dH_dq;
    dq_dir = dq_primary + dq_secondary;
else
    dq_dir = dq_primary;
end
dq_dir = dq_dir / max(norm(dq_dir), 1e-6);
cp_nom = K.control_points(q_0', p, fapf);
rho_nom = vo_distances(cp_nom, obstacles);
rho_min_nom = min(rho_nom(:));
rho_act = fapf.rho_0 + fapf.pl_act_thresh;
rho_off = rho_act + fapf.pl_hysteresis_band;
if ~isfield(plan_state,'escape_active') || isempty(plan_state.escape_active)
    plan_state.escape_active = false;
end
if plan_state.escape_active
    if rho_min_nom > rho_off, plan_state.escape_active = false; end
else
    if rho_min_nom < rho_act, plan_state.escape_active = true;  end
end
d_s_margin = fapf.d_s + fapf.pl_d_s_margin;
m_hi = fapf.pl_m_hi;
max_iter = 25; tol = 1e-4;
escape_target = zeros(4,1);
escape_mag = 0;
if plan_state.escape_active
    dq_hi = m_hi * dq_dir;
    q_hi  = q_0(:) + dq_hi;
    q_hi  = max(P.filter.q_min(:), min(P.filter.q_max(:), q_hi));
    cp_hi = K.control_points(q_hi', p, fapf);
    rho_hi = vo_distances(cp_hi, obstacles);
    safe_hi = (min(rho_hi(:)) >= d_s_margin);
    if ~safe_hi
        escape_mag = m_hi;
    else
        m_lo = 0; m_up = m_hi;
        for it = 1:max_iter %#ok<NASGU>
            m_mid = 0.5 * (m_lo + m_up);
            dq_mid = m_mid * dq_dir;
            q_mid = q_0(:) + dq_mid;
            q_mid = max(P.filter.q_min(:), min(P.filter.q_max(:), q_mid));
            cp_mid = K.control_points(q_mid', p, fapf);
            rho_mid = vo_distances(cp_mid, obstacles);
            if min(rho_mid(:)) >= d_s_margin
                m_up = m_mid;
            else
                m_lo = m_mid;
            end
            if (m_up - m_lo) < tol, break; end
        end
        escape_mag = m_up;
    end
end
max_rate = 4.0;
if isfield(plan_state,'escape_mag_prev') && ~isempty(plan_state.escape_mag_prev)
    dmax = max_rate * T_s;
    escape_mag = min(escape_mag, plan_state.escape_mag_prev + dmax);
    escape_mag = max(escape_mag, plan_state.escape_mag_prev - dmax);
end
plan_state.escape_mag_prev = escape_mag;
if plan_state.escape_active
    escape_target = escape_mag * dq_dir;
end
q_r_target = q_0(:) + escape_target;
q_r_target = max(P.filter.q_min(:), min(P.filter.q_max(:), q_r_target));
if ~isfield(plan_state,'q_r_target_filt') || isempty(plan_state.q_r_target_filt)
    plan_state.q_r_target_filt = q_r_target;
end
alpha_pre = T_s / (fapf.pl_tau_pre + T_s);
plan_state.q_r_target_filt = (1-alpha_pre)*plan_state.q_r_target_filt + alpha_pre*q_r_target;
q_r_target = plan_state.q_r_target_filt;
out.Delta_q           = q_r_target - q_0(:);
out.Delta_q_raw       = escape_target;
out.rho_mat           = rho_nom;
out.rho_min           = rho_min_nom;
out.rho_min_nom       = rho_min_nom;
out.rho_min_qr        = rho_min_nom;
out.q_r_raw           = q_r_target;
out.norm_f_t          = escape_mag;
out.escape_mag        = escape_mag;
out.escape_sat        = (escape_mag >= m_hi - 1e-3);
out.escape_active     = double(plan_state.escape_active);
out.escape_target     = escape_target;
out.planner_bound     = norm(out.Delta_q);
out.feasible          = (rho_min_nom >= fapf.d_s);
out.obstacles_pos_ref = obstacles.pos;
end

function rho = vo_distances(cp, obstacles)
nc = size(cp.pos,2); no = size(obstacles.pos,2);
rho = zeros(nc,no);
for k = 1:nc
    for j = 1:no
        rho(k,j) = norm(cp.pos(:,k) - obstacles.pos(:,j));
    end
end
end

function [q_r, v_r, a_r, state] = vo_jerk_filter(q_r_raw, state, flt, T_s)
if ~isfield(state,'initialized') || ~state.initialized
    state.q_r = q_r_raw(:); state.v_r = zeros(4,1); state.a_r = zeros(4,1);
    state.initialized = true;
    q_r = state.q_r; v_r = state.v_r; a_r = state.a_r; return;
end
u = -flt.omega_f^3*(state.q_r - q_r_raw(:)) - 3*flt.omega_f^2*state.v_r - 3*flt.omega_f*state.a_r;
jerk = max(-flt.dddq_max, min(flt.dddq_max, u));
state.q_r = state.q_r + T_s*state.v_r;
state.v_r = state.v_r + T_s*state.a_r;
state.a_r = state.a_r + T_s*jerk;
state.v_r = max(-flt.dq_max, min(flt.dq_max, state.v_r));
state.a_r = max(-flt.ddq_max, min(flt.ddq_max, state.a_r));
q_r = state.q_r; v_r = state.v_r; a_r = state.a_r;
end

function [flag, state] = vo_activation_logic(rho_min, state, fapf)
if ~isfield(state,'flag'), state.flag = 0; end
if state.flag == 0
    if rho_min <= fapf.rho_0, state.flag = 1; end
else
    if rho_min >= fapf.rho_0 + fapf.delta, state.flag = 0; end
end
flag = state.flag;
end

function [q_r, v_r, a_r, state] = vo_hermite(state, q_target, v_target, a_target, fapf, t_now, trigger) %#ok<INUSD>
if ~isfield(state,'in_transition'), state.in_transition = false; end
if ~isfield(state,'q_prev'), state.q_prev = zeros(4,1); end
if ~isfield(state,'v_prev'), state.v_prev = zeros(4,1); end
if ~isfield(state,'a_prev'), state.a_prev = zeros(4,1); end
if trigger && ~state.in_transition
    state.in_transition = true; state.t_start = t_now;
    state.q_P = state.q_prev; state.v_P = state.v_prev; state.a_P = state.a_prev;
    state.q_Q = q_target(:); state.v_Q = v_target(:); state.a_Q = a_target(:);
end
if state.in_transition
    tau = (t_now - state.t_start) / fapf.T_trans;
    if tau >= 1
        state.in_transition = false;
        q_r = q_target(:); v_r = v_target(:); a_r = a_target(:);
    else
        [q_r, v_r, a_r] = vo_hermite_eval(state.q_P,state.v_P,state.a_P,...
            state.q_Q,state.v_Q,state.a_Q,tau,fapf.T_trans);
    end
else
    q_r = q_target(:); v_r = v_target(:); a_r = a_target(:);
end
state.q_prev = q_r; state.v_prev = v_r; state.a_prev = a_r;
end

function [h, h_dot, h_ddot] = vo_hermite_eval(q_P, v_P, a_P, q_Q, v_Q, a_Q, tau, T)
c0 = q_P; c1 = T*v_P; c2 = (T^2/2)*a_P;
c3 = 10*(q_Q-q_P) - T*(6*v_P + 4*v_Q) + (T^2/2)*(a_P-a_Q);
c4 = -15*(q_Q-q_P) + T*(8*v_P + 7*v_Q) - (T^2/2)*(2*a_P-3*a_Q);
c5 = 6*(q_Q-q_P) - T*(3*v_P + 3*v_Q) + (T^2/2)*(a_P-a_Q);
h      = c0 + c1*tau + c2*tau^2 + c3*tau^3 + c4*tau^4 + c5*tau^5;
h_dot  = (c1 + 2*c2*tau + 3*c3*tau^2 + 4*c4*tau^3 + 5*c5*tau^4) / T;
h_ddot = (2*c2 + 6*c3*tau + 12*c4*tau^2 + 20*c5*tau^3) / T^2;
end

function J_dag = vo_pseudoinverse(J, lambda_damp)
J_dag = J' * (J*J' + lambda_damp*eye(size(J,1)))^(-1);
end

function [gamma_p, delta_p] = vo_planner_gain(K, P) %#ok<INUSD>
gamma_p = 0.02; delta_p = 0.01;
fprintf('Planner gain gamma_p = %.6f\n', gamma_p);
end
