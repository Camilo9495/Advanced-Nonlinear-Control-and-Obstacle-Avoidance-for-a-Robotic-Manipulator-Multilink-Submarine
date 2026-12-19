function results = simulations(mode, P, K, D, TR, PL)
% SIMULATIONS Unified simulation dispatcher
% mode: 'static' | 'dynamic' | 'stress_test'
switch lower(mode)
    case 'static',      results = run_static_all(P, K, D, TR, PL);
    case 'dynamic',     results = run_dynamic_all(P, K, D, TR, PL);
    case 'stress_test', results = run_stress_test_all(P, K, D, TR, PL);
    otherwise, error('simulations:UnknownMode', 'Unknown mode: %s', mode);
end
end

% ========================================================================
function [q_0_all, dq_0_all, ddq_0_all] = nominal_trajectory(q0, q_goal, T_end, N, method)
if nargin < 5 || isempty(method), method = 'quintic'; end
n = numel(q0); q0 = q0(:); q_goal = q_goal(:);
delta = q_goal - q0;
q_0_all = zeros(n, N); dq_0_all = zeros(n, N); ddq_0_all = zeros(n, N);
for k = 1:N
    s = (k-1)/(N-1);
    switch lower(method)
        case 'linear'
            s_q = s; s_q_dot = 1; s_q_ddot = 0;
        case 'smoothstep'
            s_q = 3*s^2 - 2*s^3; s_q_dot = 6*s - 6*s^2; s_q_ddot = 6 - 12*s;
        case 'quintic'
            s_q = 10*s^3 - 15*s^4 + 6*s^5;
            s_q_dot = 30*s^2 - 60*s^3 + 30*s^4;
            s_q_ddot = 60*s - 180*s^2 + 120*s^3;
        otherwise
            error('nominal_trajectory:UnknownMethod', 'Unknown method: %s', method);
    end
    q_0_all(:,k)   = q0 + s_q * delta;
    dq_0_all(:,k)  = (s_q_dot / T_end) * delta;
    ddq_0_all(:,k) = (s_q_ddot / T_end^2) * delta;
end
end

% ========================================================================
function [obstacles, info] = generate_random_obstacles(N_obs, q_ref, K, p, t_vec, fapf)
R_ws = sum(p.L); margin_ws = 0.02; r_obs = 0.05;
R_allowed = R_ws - margin_ws - r_obs;
v_max = 0.025; t_min = 8.0; t_max = 15.0; dt_min = 3.0;
N_retry = 50; R_CAP = 0.15;
link_weights = [0.10, 0.20, 0.30, 0.40];
obstacles.pos = zeros(3, N_obs);
obstacles.pos_init = zeros(3, N_obs);
obstacles.vel = zeros(3, N_obs);
obstacles.radius = r_obs * ones(1, N_obs);
obstacles.t_star = zeros(1, N_obs);
obstacles.x_star = zeros(3, N_obs);
obstacles.k_cp = zeros(1, N_obs);
obstacles.link_cp = zeros(1, N_obs);
info.max_norm_obs = 0; info.all_obs_inside_ws = true;
info.min_rho_nom = inf; info.all_collide = true;
info.t_star = zeros(1, N_obs); info.link_cp = zeros(1, N_obs);
info.approach = cell(1, N_obs);
span = t_max - t_min - (N_obs - 1) * dt_min;
if span < 0
    error('Cannot fit %d collisions with dt_min=%.2f in [%.1f, %.1f]', N_obs, dt_min, t_min, t_max);
end
gaps = sort(span * rand(1, N_obs));
t_stars = t_min + gaps + (0:N_obs-1) * dt_min;
x_ee_0 = K.forward(q_ref(:,1)', p);
for j = 1:N_obs
    t_star = t_stars(j);
    [~, k_star] = min(abs(t_vec - t_star));
    t_star = t_vec(k_star);
    k_prev = max(k_star - 5, 1); k_next = min(k_star + 5, numel(t_vec));
    x_prev = K.forward(q_ref(:,k_prev)', p);
    x_next = K.forward(q_ref(:,k_next)', p);
    u_local = (x_next(:) - x_prev(:));
    u_local = u_local / max(norm(u_local), 1e-6);
    cp_all = K.control_points(q_ref(:,k_star)', p, fapf);
    nc = size(cp_all.pos, 2);
    valid = true(1, nc);
    for kk = 1:nc
        if norm(cp_all.pos(:,kk)) > R_allowed, valid(kk) = false; end
    end
    idx_valid = find(valid);
    if isempty(idx_valid), error('No valid CPs at t* = %.2f s', t_star); end
    if strcmpi(fapf.mc_target_mode, 'ee-only')
        idx_ee = idx_valid(cp_all.link(idx_valid) == 4);
        if isempty(idx_ee), error('No valid EE CPs at t* = %.2f s', t_star); end
        k_cp = idx_ee(randi(numel(idx_ee)));
    else
        valid_links = cp_all.link(idx_valid);
        w = link_weights(valid_links); w = w / sum(w);
        cw = cumsum(w);
        k_cp = idx_valid(find(rand <= cw, 1, 'first'));
        if isempty(k_cp), k_cp = idx_valid(end); end
    end
    x_star = cp_all.pos(:, k_cp); x_star = x_star(:);
    link_cp = cp_all.link(k_cp);
    R_sample = min(v_max * t_star, R_CAP);
    R_sample = min(R_sample, max(0.01, R_allowed - norm(x_star)));
    placed = false;
    for attempt = 1:N_retry %#ok<NASGU>
        r_rand = R_sample * rand^(1/3);
        u_hat = [];
        for tt = 1:30 %#ok<NASGU>
            phi_t = acos(2*rand - 1); theta_t = 2*pi*rand;
            uh = [sin(phi_t)*cos(theta_t); sin(phi_t)*sin(theta_t); cos(phi_t)];
            if uh' * u_local > -0.5, u_hat = uh; break; end
        end
        if isempty(u_hat), continue; end
        x_init = x_star + r_rand * u_hat;
        v_j = (x_star - x_init) / t_star;
        if norm(v_j) > v_max, continue; end
        if norm(x_init) > R_allowed, continue; end
        if norm(x_init - x_ee_0(:)) < 2 * r_obs, continue; end
        overlap = false;
        for k = 1:j-1
            if norm(x_init - obstacles.pos_init(:,k)) < 2.5 * r_obs
                overlap = true; break;
            end
        end
        if overlap, continue; end
        obstacles.pos_init(:,j) = x_init;
        obstacles.pos(:,j) = x_init;
        obstacles.vel(:,j) = v_j;
        obstacles.t_star(j) = t_star;
        obstacles.x_star(:,j) = x_star;
        obstacles.k_cp(j) = k_cp;
        obstacles.link_cp(j) = link_cp;
        placed = true;
        break;
    end
    if ~placed
        x_init = x_star - 0.01 * [0; 0; 1];
        v_j = (x_star - x_init) / t_star;
        obstacles.pos_init(:,j) = x_init;
        obstacles.pos(:,j) = x_init;
        obstacles.vel(:,j) = v_j;
        obstacles.t_star(j) = t_star;
        obstacles.x_star(:,j) = x_star;
        obstacles.k_cp(j) = k_cp;
        obstacles.link_cp(j) = link_cp;
        info.all_obs_inside_ws = false;
    end
    v_hat = obstacles.vel(:,j) / max(norm(obstacles.vel(:,j)), 1e-9);
    cos_a = v_hat' * u_local;
    if cos_a < -0.5, info.approach{j} = 'head-on';
    elseif cos_a > 0.5, info.approach{j} = 'overtaking';
    else, info.approach{j} = 'lateral'; end
    x_obs_at_tstar = obstacles.pos_init(:,j) + obstacles.vel(:,j) * t_star;
    rho_at_tstar = norm(x_obs_at_tstar - x_star);
    info.min_rho_nom = min(info.min_rho_nom, rho_at_tstar);
    if rho_at_tstar >= r_obs, info.all_collide = false; end
    info.max_norm_obs = max(info.max_norm_obs, max(norm(obstacles.pos_init(:,j)), norm(x_star)));
    info.t_star(j) = t_star;
    info.link_cp(j) = link_cp;
end
end

% ========================================================================
function results = run_static_all(P, K, D, TR, PL)
results = struct();
fprintf('\n[E2] Obstaculo estatico (sin blend)...\n');
P_no = P; P_no.fapf.pl_use_blend = false;
results.E2_noBlend = run_static(P_no, K, D, TR, PL);
fprintf('\n[E2] Obstaculo estatico (con blend quintic)...\n');
P_yes = P; P_yes.fapf.pl_use_blend = true;
results.E2 = run_static(P_yes, K, D, TR, PL);
fprintf('\n[E5] Histeresis (= E2)...\n');
results.E5 = results.E2;
fprintf('\n[E7] Saturacion...\n');
results.E7 = run_torque_sat(results.E2, P);
end

function log_data = run_static(P, K, D, TR, PL)
sim = P.sim; p = P.robot; h = P.hydro; b = P.buoy;
fapf = P.fapf; flt = P.filter; tr = P.tracker;
n = p.n;
t = 0:sim.T_s:sim.T_end_fapf; N = length(t);
q = sim.q0(:); q_dot = zeros(n,1);
[q_0_all, ~, ~] = nominal_trajectory(sim.q0(:), sim.q_goal(:), ...
                                     sim.T_end_fapf, N, 'quintic');
k_obs = round(0.50*N);
x_obs = K.forward(q_0_all(:,k_obs)', p);
obstacles.pos = x_obs(:) + [0; 0.30; 0];
obstacles.vel = zeros(3,1);
obstacles.radius = fapf.obs_radius;
log_data = init_logs_static(N, n, fapf.M_i * n);
fs = struct(); fs.initialized = false;
as = struct(); plan_state = struct(); blend_state = struct();
fis = readfis('compensador_fapf.fis');
alpha_tau = 0.15; tau_filt = zeros(n,1);
for k = 1:N
    q_0 = q_0_all(:,k);
    [out, plan_state] = PL.compute_all(q, q_0, obstacles, fis, fapf, P, K, plan_state);
    rho_min = out.rho_min;
    [flag, as] = PL.activation_logic(rho_min, as, fapf);
    if fapf.pl_use_blend
        [q_r_raw_blend, ~, ~, blend_state] = apply_activation_blend_local( ...
            out.q_r_raw, out.escape_active, t(k), fapf, sim.T_s, blend_state);
    else
        q_r_raw_blend = out.q_r_raw;
    end
    [q_r, v_r, a_r, fs] = PL.jerk_filter(q_r_raw_blend, fs, flt, sim.T_s);
    tau = TR.ctc(q, q_dot, q_r, v_r, a_r, p, h, b, tr, D);
    tau = alpha_tau * tau + (1-alpha_tau) * tau_filt;
    tau_filt = tau;
    q_ddot = D.full(q, q_dot, tau, zeros(3,1), p, h, b);
    log_data = log_step_static(log_data, k, t(k), q, q_dot, q_ddot, tau, q_r, v_r, a_r, ...
        rho_min, flag, out, q_0, obstacles, K, P);
    if k < N
        q = q + sim.T_s*q_dot + 0.5*sim.T_s^2*q_ddot;
        q_dot = q_dot + sim.T_s*q_ddot;
    end
end
log_data.obstacles_pos = obstacles.pos;
log_data.use_blend = fapf.pl_use_blend;
[~, kcrit] = min(log_data.rho_min);
cp_crit = K.control_points(log_data.q_r(:,kcrit)', p, fapf);
rho_crit = zeros(size(cp_crit.pos,2), size(obstacles.pos,2));
for kk = 1:size(cp_crit.pos,2)
    for jj = 1:size(obstacles.pos,2)
        rho_crit(kk,jj) = norm(cp_crit.pos(:,kk) - obstacles.pos(:,jj));
    end
end
log_data.cp_heatmap = rho_crit;
log_data.cp_heatmap_time = log_data.t(kcrit);
log_data.cp_heatmap_links = cp_crit.link;
log_data.kcrit = kcrit;
end

function sat_data = run_torque_sat(log, P)
tr = P.tracker;
tau_max_m = repmat(tr.tau_max(:), 1, length(log.t));
tol = 1e-6;
sat_activa = abs(log.tau) >= (tau_max_m - tol);
sat_data.max_tau = max(abs(log.tau(:)));
sat_data.num_sat = sum(sat_activa(:));
sat_data.pct_sat = 100*sat_data.num_sat/numel(sat_activa);
sat_data.log = log;
sat_data.sat_activa = sat_activa;
fprintf('max(|tau|) = %.4f N m\n', sat_data.max_tau);
fprintf('Saturadas: %d / %d (%.2f%%)\n', ...
    sat_data.num_sat, numel(sat_activa), sat_data.pct_sat);
end

function [q_r, v_r, a_r, state] = apply_activation_blend_local(q_target, active, ...
                                                          t_now, fapf, T_s, state)
if ~isfield(state,'initialized') || ~state.initialized
    state.initialized = true;
    state.q_prev = q_target(:);
    state.q_r = q_target(:);
    state.v_r = zeros(size(q_target(:)));
    state.a_r = zeros(size(q_target(:)));
    state.in_blend = false;
    state.active_prev = active;
end
if active ~= state.active_prev
    state.in_blend = true;
    state.t_blend_start = t_now;
    state.q_blend_start = state.q_r;
    state.v_blend_start = state.v_r;
    state.a_blend_start = state.a_r;
    state.q_blend_end = q_target(:);
    state.active_prev = active;
end
if state.in_blend
    tau_b = (t_now - state.t_blend_start) / fapf.pl_T_blend;
    if tau_b >= 1
        state.in_blend = false;
        state.q_r = q_target(:);
        state.v_r = zeros(size(q_target(:)));
        state.a_r = zeros(size(q_target(:)));
    else
        s_b = 10*tau_b^3 - 15*tau_b^4 + 6*tau_b^5;
        sd_b = (30*tau_b^2 - 60*tau_b^3 + 30*tau_b^4) / fapf.pl_T_blend;
        sdd_b = (60*tau_b - 180*tau_b^2 + 120*tau_b^3) / fapf.pl_T_blend^2;
        state.q_r = state.q_blend_start + s_b * (state.q_blend_end - state.q_blend_start);
        state.v_r = sd_b * (state.q_blend_end - state.q_blend_start);
        state.a_r = sdd_b * (state.q_blend_end - state.q_blend_start);
    end
end
q_r = state.q_r; v_r = state.v_r; a_r = state.a_r;
end

function log_data = init_logs_static(N, n, n_cp)
log_data.t = zeros(1,N); log_data.q = zeros(n,N);
log_data.q_dot = zeros(n,N); log_data.q_ddot = zeros(n,N);
log_data.q_0 = zeros(n,N); log_data.q_r_raw = zeros(n,N);
log_data.q_r_blended = zeros(n,N); log_data.tau = zeros(n,N);
log_data.q_r = zeros(n,N); log_data.q_r_dot = zeros(n,N);
log_data.q_r_ddot = zeros(n,N);
log_data.rho_min = zeros(1,N); log_data.rho_min_nom = zeros(1,N);
log_data.rho_min_qr = zeros(1,N); log_data.rho_min_q = zeros(1,N);
log_data.flag = zeros(1,N); log_data.norm_Delta_q = zeros(1,N);
log_data.escape_mag = zeros(1,N); log_data.escape_sat = zeros(1,N);
log_data.escape_active = zeros(1,N); log_data.e = zeros(n,N);
log_data.x_nominal = zeros(N,3); log_data.x_modified = zeros(N,3);
log_data.obstacles_pos = [];
log_data.small_gain = zeros(1,N); log_data.norm_J = zeros(1,N);
log_data.rho_cp = zeros(n_cp, N); log_data.link_min_dist = zeros(n, N);
end

function log_data = log_step_static(log_data, k, tk, q, q_dot, q_ddot, tau, q_r, v_r, a_r, ...
                             rho_min, flag, out, q_0, obstacles, K, P)
p = P.robot; fapf = P.fapf;
log_data.t(k) = tk;
log_data.q(:,k) = q;
log_data.q_dot(:,k) = q_dot;
log_data.q_ddot(:,k) = q_ddot;
log_data.q_0(:,k) = q_0;
log_data.q_r_raw(:,k) = out.q_r_raw;
log_data.tau(:,k) = tau;
log_data.q_r(:,k) = q_r;
log_data.q_r_dot(:,k) = v_r;
log_data.q_r_ddot(:,k) = a_r;
log_data.rho_min(k) = rho_min;
log_data.flag(k) = flag;
log_data.norm_Delta_q(k) = norm(out.Delta_q);
log_data.e(:,k) = q_r - q;
log_data.escape_mag(k) = out.escape_mag;
log_data.escape_sat(k) = double(out.escape_sat);
log_data.escape_active(k) = out.escape_active;
log_data.rho_min_nom(k) = out.rho_min_nom;
J_q = K.jacobian(q', p);
log_data.norm_J(k) = norm(J_q, 2);
log_data.small_gain(k) = fapf.alpha * log_data.norm_J(k);
if isfield(out, 'obstacles_pos_ref') && ~isempty(out.obstacles_pos_ref)
    cp_real = K.control_points(q_r', p, fapf);
    obs_pos = out.obstacles_pos_ref;
    rho_real = inf;
    for kk = 1:size(cp_real.pos,2)
        for jj = 1:size(obs_pos,2)
            rho_real = min(rho_real, norm(cp_real.pos(:,kk) - obs_pos(:,jj)));
        end
    end
    log_data.rho_min_qr(k) = rho_real;
else
    log_data.rho_min_qr(k) = rho_min;
end
cp_actual = K.control_points(q', p, fapf);
rho_q = inf;
for kk = 1:size(cp_actual.pos,2)
    for jj = 1:size(obstacles.pos,2)
        rho_q = min(rho_q, norm(cp_actual.pos(:,kk) - obstacles.pos(:,jj)));
    end
end
log_data.rho_min_q(k) = rho_q;
for kk = 1:size(cp_actual.pos,2)
    dk = inf;
    for jj = 1:size(obstacles.pos,2)
        dk = min(dk, norm(cp_actual.pos(:,kk) - obstacles.pos(:,jj)));
    end
    log_data.rho_cp(kk, k) = dk;
end
for L = 1:p.n
    idx = cp_actual.link == L;
    log_data.link_min_dist(L, k) = min(log_data.rho_cp(idx, k));
end
log_data.x_nominal(k,:) = K.forward(q_0', p)';
log_data.x_modified(k,:) = K.forward(q_r', p)';
end

% ========================================================================
function results = run_dynamic_all(P, K, D, TR, PL)
results = struct();
fprintf('\n[E3] Dinamico 1...\n');           results.E3 = run_dynamic_1(P, K, D, TR, PL);
fprintf('\n[E4] Dinamico 2...\n');           results.E4 = run_dynamic_2(P, K, D, TR, PL);
fprintf('\n[E4c] Dinamico + corriente...\n'); results.E4_current = run_dynamic_current(P, K, D, TR, PL);
end

function log_data = run_dynamic_1(P, K, D, TR, PL)
sim = P.sim; p = P.robot; h = P.hydro; b = P.buoy;
fapf = P.fapf; flt = P.filter; tr = P.tracker;
n = p.n; t = 0:sim.T_s:sim.T_end_fapf; N = length(t);
q = sim.q0(:); q_dot = zeros(n,1);
[q_0_all, ~, ~] = nominal_trajectory(sim.q0(:), sim.q_goal(:), ...
                                     sim.T_end_fapf, N, 'quintic');
k_obs = round(0.5*N);
x_path = K.forward(q_0_all(:,k_obs)', p);
obstacles.pos = x_path(:) + [0; 0.30; 0];
obstacles.vel = [0; -0.015; 0];
obstacles.radius = fapf.obs_radius;
log_data = init_logs_dynamic(N, n, 1, fapf.M_i);
fs = struct(); fs.initialized = false;
as = struct(); plan_state = struct();
fis = readfis('compensador_fapf.fis');
alpha_tau = 0.15; tau_filt = zeros(n,1);
v_current = zeros(3,1);
for k = 1:N
    q_0 = q_0_all(:,k);
    log_data.obstacles_traj(:, :, k) = obstacles.pos;
    [out, plan_state] = PL.compute_all(q, q_0, obstacles, fis, fapf, P, K, plan_state);
    rho_min = out.rho_min;
    [flag, as] = PL.activation_logic(rho_min, as, fapf);
    [q_r, v_r, a_r, fs] = PL.jerk_filter(out.q_r_raw, fs, flt, sim.T_s);
    tau = TR.ctc(q, q_dot, q_r, v_r, a_r, p, h, b, tr, D);
    tau = alpha_tau * tau + (1-alpha_tau) * tau_filt;
    tau_filt = tau;
    q_ddot = D.full(q, q_dot, tau, v_current, p, h, b);
    log_data = log_step_dynamic(log_data, k, t(k), q, q_dot, q_ddot, tau, q_r, v_r, a_r, ...
        rho_min, flag, out, obstacles, q_0, K, P, v_current);
    if k < N
        q = q + sim.T_s*q_dot + 0.5*sim.T_s^2*q_ddot;
        q_dot = q_dot + sim.T_s*q_ddot;
        obstacles.pos = obstacles.pos + sim.T_s*obstacles.vel;
    end
end
log_data.obstacles_pos = squeeze(log_data.obstacles_traj(:,:,end));
log_data.obstacles_vel = obstacles.vel;
[~, kcrit] = min(log_data.rho_min);
log_data.kcrit = kcrit;
cp_crit = K.control_points(log_data.q_r(:,kcrit)', p, fapf);
rho_crit = zeros(size(cp_crit.pos,2), size(obstacles.pos,2));
for kk = 1:size(cp_crit.pos,2)
    for jj = 1:size(obstacles.pos,2)
        rho_crit(kk,jj) = norm(cp_crit.pos(:,kk) - obstacles.pos(:,jj));
    end
end
log_data.cp_heatmap = rho_crit;
log_data.cp_heatmap_time = log_data.t(kcrit);
log_data.cp_heatmap_links = cp_crit.link;
end

function log_data = run_dynamic_2(P, K, D, TR, PL)
sim = P.sim; p = P.robot; h = P.hydro; b = P.buoy;
fapf = P.fapf; flt = P.filter; tr = P.tracker;
n = p.n; t = 0:sim.T_s:sim.T_end_fapf; N = length(t);
q = sim.q0(:); q_dot = zeros(n,1);
[q_0_all, ~, ~] = nominal_trajectory(sim.q0(:), sim.q_goal(:), ...
                                     sim.T_end_fapf, N, 'quintic');
k1 = round(0.4*N); k2 = round(0.6*N);
x1 = K.forward(q_0_all(:,k1)', p);
x2 = K.forward(q_0_all(:,k2)', p);
obstacles.pos = [x1(:) + [0; 0.20; 0], x2(:) + [0; -0.20; 0]];
obstacles.vel = [-0.0075 0.0075; 0 0; 0 0];
obstacles.radius = fapf.obs_radius * ones(1,2);
log_data = init_logs_dynamic(N, n, 2, fapf.M_i);
fs = struct(); fs.initialized = false;
as = struct(); plan_state = struct();
fis = readfis('compensador_fapf.fis');
alpha_tau = 0.15; tau_filt = zeros(n,1);
v_current = zeros(3,1);
for k = 1:N
    q_0 = q_0_all(:,k);
    log_data.obstacles_traj(:, :, k) = obstacles.pos;
    [out, plan_state] = PL.compute_all(q, q_0, obstacles, fis, fapf, P, K, plan_state);
    rho_min = out.rho_min;
    [flag, as] = PL.activation_logic(rho_min, as, fapf);
    [q_r, v_r, a_r, fs] = PL.jerk_filter(out.q_r_raw, fs, flt, sim.T_s);
    tau = TR.ctc(q, q_dot, q_r, v_r, a_r, p, h, b, tr, D);
    tau = alpha_tau * tau + (1-alpha_tau) * tau_filt;
    tau_filt = tau;
    q_ddot = D.full(q, q_dot, tau, v_current, p, h, b);
    log_data = log_step_dynamic(log_data, k, t(k), q, q_dot, q_ddot, tau, q_r, v_r, a_r, ...
        rho_min, flag, out, obstacles, q_0, K, P, v_current);
    if k < N
        q = q + sim.T_s*q_dot + 0.5*sim.T_s^2*q_ddot;
        q_dot = q_dot + sim.T_s*q_ddot;
        obstacles.pos = obstacles.pos + sim.T_s*obstacles.vel;
    end
end
log_data.obstacles_pos = squeeze(log_data.obstacles_traj(:,:,end));
log_data.obstacles_vel = obstacles.vel;
[~, kcrit] = min(log_data.rho_min);
log_data.kcrit = kcrit;
cp_crit = K.control_points(log_data.q_r(:,kcrit)', p, fapf);
rho_crit = zeros(size(cp_crit.pos,2), size(obstacles.pos,2));
for kk = 1:size(cp_crit.pos,2)
    for jj = 1:size(obstacles.pos,2)
        rho_crit(kk,jj) = norm(cp_crit.pos(:,kk) - obstacles.pos(:,jj));
    end
end
log_data.cp_heatmap = rho_crit;
log_data.cp_heatmap_time = log_data.t(kcrit);
log_data.cp_heatmap_links = cp_crit.link;
end

function log_data = run_dynamic_current(P, K, D, TR, PL)
sim = P.sim; p = P.robot; h = P.hydro; b = P.buoy;
fapf = P.fapf; flt = P.filter; tr = P.tracker;
n = p.n; t = 0:sim.T_s:sim.T_end_fapf; N = length(t);
q = sim.q0(:); q_dot = zeros(n,1);
[q_0_all, ~, ~] = nominal_trajectory(sim.q0(:), sim.q_goal(:), ...
                                     sim.T_end_fapf, N, 'quintic');
k1 = round(0.4*N); k2 = round(0.6*N);
x1 = K.forward(q_0_all(:,k1)', p);
x2 = K.forward(q_0_all(:,k2)', p);
obstacles.pos = [x1(:) + [0; 0.20; 0], x2(:) + [0; -0.20; 0]];
obstacles.vel = [-0.0075 0.0075; 0 0; 0 0];
obstacles.radius = fapf.obs_radius * ones(1,2);
t_start = 14.0; t_end = 15.0;
v_current_mag = [0; 1.0; -1.0];
fprintf('  [E4c] Corriente subita:\n');
fprintf('    t_start = %.2f s, t_end = %.2f s\n', t_start, t_end);
fprintf('    v_current = [%.2f, %.2f, %.2f] m/s (magnitud = %.2f m/s)\n', ...
    v_current_mag, norm(v_current_mag));
log_data = init_logs_dynamic(N, n, 2, fapf.M_i);
fs = struct(); fs.initialized = false;
as = struct(); plan_state = struct();
fis = readfis('compensador_fapf.fis');
alpha_tau = 0.15; tau_filt = zeros(n,1);
for k = 1:N
    q_0 = q_0_all(:,k);
    log_data.obstacles_traj(:, :, k) = obstacles.pos;
    if t(k) >= t_start && t(k) <= t_end
        v_current = v_current_mag;
    else
        v_current = zeros(3,1);
    end
    [out, plan_state] = PL.compute_all(q, q_0, obstacles, fis, fapf, P, K, plan_state);
    rho_min = out.rho_min;
    [flag, as] = PL.activation_logic(rho_min, as, fapf);
    [q_r, v_r, a_r, fs] = PL.jerk_filter(out.q_r_raw, fs, flt, sim.T_s);
    tau = TR.ctc(q, q_dot, q_r, v_r, a_r, p, h, b, tr, D);
    tau = alpha_tau * tau + (1-alpha_tau) * tau_filt;
    tau_filt = tau;
    q_ddot = D.full(q, q_dot, tau, v_current, p, h, b);
    log_data = log_step_dynamic(log_data, k, t(k), q, q_dot, q_ddot, tau, q_r, v_r, a_r, ...
        rho_min, flag, out, obstacles, q_0, K, P, v_current);
    if k < N
        q = q + sim.T_s*q_dot + 0.5*sim.T_s^2*q_ddot;
        q_dot = q_dot + sim.T_s*q_ddot;
        obstacles.pos = obstacles.pos + sim.T_s*obstacles.vel;
    end
end
log_data.obstacles_pos = squeeze(log_data.obstacles_traj(:,:,end));
log_data.obstacles_vel = obstacles.vel;
log_data.t_start = t_start; log_data.t_end = t_end;
log_data.v_current_mag = v_current_mag;
[~, kcrit] = min(log_data.rho_min);
log_data.kcrit = kcrit;
cp_crit = K.control_points(log_data.q_r(:,kcrit)', p, fapf);
rho_crit = zeros(size(cp_crit.pos,2), size(obstacles.pos,2));
for kk = 1:size(cp_crit.pos,2)
    for jj = 1:size(obstacles.pos,2)
        rho_crit(kk,jj) = norm(cp_crit.pos(:,kk) - obstacles.pos(:,jj));
    end
end
log_data.cp_heatmap = rho_crit;
log_data.cp_heatmap_time = log_data.t(kcrit);
log_data.cp_heatmap_links = cp_crit.link;
end

function log_data = init_logs_dynamic(N, n, N_obs, M_i)
log_data.t = zeros(1,N); log_data.q = zeros(n,N);
log_data.q_dot = zeros(n,N); log_data.q_ddot = zeros(n,N);
log_data.q_0 = zeros(n,N); log_data.q_r_raw = zeros(n,N);
log_data.tau = zeros(n,N); log_data.q_r = zeros(n,N);
log_data.q_r_dot = zeros(n,N); log_data.q_r_ddot = zeros(n,N);
log_data.rho_min = zeros(1,N); log_data.rho_min_nom = zeros(1,N);
log_data.rho_min_qr = zeros(1,N); log_data.rho_min_q = zeros(1,N);
log_data.flag = zeros(1,N); log_data.norm_Delta_q = zeros(1,N);
log_data.escape_mag = zeros(1,N); log_data.escape_sat = zeros(1,N);
log_data.escape_active = zeros(1,N); log_data.e = zeros(n,N);
log_data.x_nominal = zeros(N,3); log_data.x_modified = zeros(N,3);
log_data.obstacles_pos = []; log_data.obstacles_vel = [];
log_data.obstacles_traj = zeros(3, N_obs, N);
log_data.v_obs_norm = zeros(1,N); log_data.v_current = zeros(3,N);
log_data.rho_cp = zeros(n * M_i, N);
log_data.link_min_dist = zeros(n, N);
log_data.kcrit = 1;
end

function log_data = log_step_dynamic(log_data, k, tk, q, q_dot, q_ddot, tau, q_r, v_r, a_r, ...
                             rho_min, flag, out, obstacles, q_0, K, P, v_current)
p = P.robot; fapf = P.fapf;
log_data.t(k) = tk;
log_data.q(:,k) = q;
log_data.q_dot(:,k) = q_dot;
log_data.q_ddot(:,k) = q_ddot;
log_data.q_0(:,k) = q_0;
log_data.q_r_raw(:,k) = out.q_r_raw;
log_data.tau(:,k) = tau;
log_data.q_r(:,k) = q_r;
log_data.q_r_dot(:,k) = v_r;
log_data.q_r_ddot(:,k) = a_r;
log_data.rho_min(k) = rho_min;
log_data.flag(k) = flag;
log_data.norm_Delta_q(k) = norm(out.Delta_q);
log_data.e(:,k) = q_r - q;
log_data.escape_mag(k) = out.escape_mag;
log_data.escape_sat(k) = double(out.escape_sat);
log_data.escape_active(k) = out.escape_active;
log_data.rho_min_nom(k) = out.rho_min_nom;
log_data.v_current(:,k) = v_current;
if isfield(out, 'obstacles_pos_ref') && ~isempty(out.obstacles_pos_ref)
    cp_real = K.control_points(q_r', p, fapf);
    obs_pos = out.obstacles_pos_ref;
    rho_real = inf;
    for kk = 1:size(cp_real.pos,2)
        for jj = 1:size(obs_pos,2)
            rho_real = min(rho_real, norm(cp_real.pos(:,kk) - obs_pos(:,jj)));
        end
    end
    log_data.rho_min_qr(k) = rho_real;
else
    log_data.rho_min_qr(k) = rho_min;
end
cp_actual = K.control_points(q', p, fapf);
rho_q = inf;
for kk = 1:size(cp_actual.pos,2)
    for jj = 1:size(obstacles.pos,2)
        rho_q = min(rho_q, norm(cp_actual.pos(:,kk) - obstacles.pos(:,jj)));
    end
end
log_data.rho_min_q(k) = rho_q;
cp_ref = K.control_points(q_r', p, fapf);
for kk = 1:size(cp_ref.pos,2)
    dk = inf;
    for jj = 1:size(obstacles.pos,2)
        dk = min(dk, norm(cp_ref.pos(:,kk) - obstacles.pos(:,jj)));
    end
    log_data.rho_cp(kk, k) = dk;
end
for L = 1:p.n
    idx = cp_ref.link == L;
    log_data.link_min_dist(L, k) = min(log_data.rho_cp(idx, k));
end
log_data.x_nominal(k,:) = K.forward(q_0', p)';
log_data.x_modified(k,:) = K.forward(q_r', p)';
end

% ========================================================================
function campaign = run_stress_test_all(P, K, D, TR, PL)
N_list = [1 2 3]; n_seeds = 20; T_end = 16;
campaign.N_list = N_list; campaign.n_seeds = n_seeds; campaign.T_end = T_end;
campaign.results = cell(numel(N_list), 1);
fprintf('============================================================\n');
fprintf('   MONTE CARLO ROBUSTNESS CAMPAIGN (PB planner, AUV-aware)\n');
fprintf('   Target Mode : %s\n', P.fapf.mc_target_mode);
fprintf('   Metric      : protectable clearance (exposed CPs only)\n');
fprintf('   Escape      : COMPOSITE perpendicular (multi-obstacle aware)\n');
fprintf('============================================================\n');
t = 0:P.sim.T_s:T_end; N = numel(t);
n = P.robot.n;
q_0_all = zeros(n,N);
for k = 1:N
    s = (k-1)/(N-1);
    q_0_all(:,k) = P.sim.q0(:) + s*(P.sim.q_goal(:) - P.sim.q0(:));
end
for iN = 1:numel(N_list)
    N_obs = N_list(iN);
    fprintf('\n========== N = %d obstacles ==========\n', N_obs);
    rho_qr=zeros(n_seeds,1); rho_qr_whole=zeros(n_seeds,1); rho_q=zeros(n_seeds,1);
    rho_nom=zeros(n_seeds,1); rho_qr_target=zeros(n_seeds,1);
    rmse=zeros(n_seeds,1); tau_max=zeros(n_seeds,1);
    sat_pct=zeros(n_seeds,1); sat_escape_pct=zeros(n_seeds,1);
    t_activation=nan(n_seeds,1);
    ok=false(n_seeds,1); warn=false(n_seeds,1); fail_raw=false(n_seeds,1);
    fail=false(n_seeds,1); fail_structural=false(n_seeds,1); structural=false(n_seeds,1);
    challenged=false(n_seeds,1); obs_in_ws=false(n_seeds,1);
    t_star_cell=cell(n_seeds,1); link_cp_cell=cell(n_seeds,1);
    approach_cell=cell(n_seeds,1); traj_cell=cell(n_seeds,1);
    for s = 1:n_seeds
        seed = 1000*iN + s;
        rng(seed, 'twister');
        [r, info] = run_one_mc(P, K, D, TR, PL, N_obs, T_end, q_0_all);
        rho_qr(s) = min(r.rho_min_qr);
        rho_qr_whole(s) = min(r.rho_min_qr_whole);
        rho_q(s) = min(r.rho_min_q);
        rho_nom(s) = min(r.rho_min_nom);
        rho_qr_target(s) = min(r.rho_min_qr_target);
        e = r.q_r - r.q;
        rmse(s) = sqrt(mean(e(:).^2));
        tau_max(s) = max(abs(r.tau(:)));
        tau_lim = repmat(P.tracker.tau_max(:), 1, numel(r.t));
        sat_pct(s) = 100 * sum(abs(r.tau) >= tau_lim - 1e-6, 'all') / numel(r.tau);
        sat_escape_pct(s) = 100 * sum(r.escape_sat > 0) / numel(r.t);
        idx_act = find(r.escape_active > 0, 1, 'first');
        if ~isempty(idx_act), t_activation(s) = r.t(idx_act); end
        ok(s) = rho_qr(s) > P.fapf.d_s;
        warn(s) = ~ok(s) && rho_qr(s) > P.fapf.obs_radius;
        fail_raw(s) = ~ok(s) && ~warn(s);
        structural(s) = all(info.link_cp == 1);
        fail_structural(s) = fail_raw(s) && structural(s);
        fail(s) = fail_raw(s) && ~structural(s);
        challenged(s) = info.all_collide;
        obs_in_ws(s) = info.all_obs_inside_ws;
        t_star_cell{s} = info.t_star;
        link_cp_cell{s} = info.link_cp;
        approach_cell{s} = info.approach;
        traj_cell{s} = r;
        if ok(s), st = 'OK';
        elseif warn(s), st = 'WARN';
        elseif fail_structural(s), st = 'STRUC';
        else, st = 'FAIL'; end
        links_str = strtrim(sprintf('%d ', info.link_cp));
        fprintf('  [%4d] rho_prot=%+.3f | kcrit=%d | links=[%s] | %s\n', ...
            seed, rho_qr(s), r.kcrit_link, links_str, st);
    end
    campaign.results{iN}.N = N_obs;
    campaign.results{iN}.rho_qr = rho_qr;
    campaign.results{iN}.rho_qr_whole = rho_qr_whole;
    campaign.results{iN}.rho_q = rho_q;
    campaign.results{iN}.rho_nom = rho_nom;
    campaign.results{iN}.rho_qr_target = rho_qr_target;
    campaign.results{iN}.rmse = rmse;
    campaign.results{iN}.tau_max = tau_max;
    campaign.results{iN}.sat_pct = sat_pct;
    campaign.results{iN}.sat_escape_pct = sat_escape_pct;
    campaign.results{iN}.t_activation = t_activation;
    campaign.results{iN}.ok = ok;
    campaign.results{iN}.warn = warn;
    campaign.results{iN}.fail = fail;
    campaign.results{iN}.fail_raw = fail_raw;
    campaign.results{iN}.fail_structural = fail_structural;
    campaign.results{iN}.structural = structural;
    campaign.results{iN}.challenged = challenged;
    campaign.results{iN}.obs_in_ws = obs_in_ws;
    campaign.results{iN}.t_star = t_star_cell;
    campaign.results{iN}.link_cp = link_cp_cell;
    campaign.results{iN}.approach = approach_cell;
    campaign.results{iN}.traj = traj_cell;
    fprintf('  -> OK %2d | WARN %2d | FAIL %2d | STRUC %2d\n', ...
        sum(ok), sum(warn), sum(fail), sum(fail_structural));
end
print_statistical_summary(campaign, P);
end

function [r, info] = run_one_mc(P, K, D, TR, PL, N_obs, T_end, q_nominal)
P.sim.T_end_fapf = T_end;
sim = P.sim; p = P.robot; h = P.hydro; b = P.buoy;
fapf = P.fapf; flt = P.filter; tr = P.tracker;
n = p.n; t = 0:sim.T_s:T_end; N = numel(t);
q = sim.q0(:); q_dot = zeros(n,1);
[obstacles, info] = generate_random_obstacles(N_obs, q_nominal, K, p, t, fapf);
k_cp_list = obstacles.k_cp;
r_hull = fapf.r_hull_exposed;
r.t = t; r.q = zeros(n,N); r.q_0 = q_nominal;
r.q_r = zeros(n,N); r.q_dot = zeros(n,N); r.tau = zeros(n,N);
r.rho_min_qr = zeros(1,N); r.rho_min_qr_whole = zeros(1,N);
r.rho_min_qr_target = zeros(1,N); r.rho_min_q = zeros(1,N);
r.rho_min_nom = zeros(1,N); r.escape_active = zeros(1,N);
r.escape_sat = zeros(1,N); r.cp_link_at_min = zeros(1,N);
r.cp_link_prot_min = zeros(1,N); r.x_nominal = zeros(N,3);
r.x_modified = zeros(N,3);
fs = struct(); fs.initialized = false;
as = struct(); plan_state = struct();
fis = struct();
alpha_tau = 0.15; tau_filt = zeros(n,1);
for k = 1:N
    q_0 = q_nominal(:,k);
    obstacles.pos = obstacles.pos_init + t(k) * obstacles.vel;
    [out, plan_state] = PL.compute_all(q, q_0, obstacles, fis, fapf, P, K, plan_state);
    [~, as] = PL.activation_logic(out.rho_min, as, fapf);
    [q_r, v_r, a_r, fs] = PL.jerk_filter(out.q_r_raw, fs, flt, sim.T_s);
    tau = TR.ctc(q, q_dot, q_r, v_r, a_r, p, h, b, tr, D);
    tau = alpha_tau*tau + (1-alpha_tau)*tau_filt;
    tau_filt = tau;
    q_ddot = D.full(q, q_dot, tau, zeros(3,1), p, h, b);
    r.t(k) = t(k); r.q(:,k) = q; r.q_r(:,k) = q_r;
    r.q_dot(:,k) = q_dot; r.tau(:,k) = tau;
    r.rho_min_nom(k) = out.rho_min_nom;
    r.escape_active(k) = out.escape_active;
    r.escape_sat(k) = out.escape_sat;
    r.x_nominal(k,:) = K.forward(q_0', p)';
    r.x_modified(k,:) = K.forward(q_r', p)';
    cp_r = K.control_points(q_r', p, fapf);
    rho_all = inf; rho_prot = inf; rho_tgt = inf;
    cp_link_all = 1; cp_link_prot = 1;
    for kk = 1:size(cp_r.pos,2)
        is_protectable = norm(cp_r.pos(:,kk)) > r_hull;
        for j = 1:size(obstacles.pos,2)
            d = norm(cp_r.pos(:,kk) - obstacles.pos(:,j));
            if d < rho_all, rho_all = d; cp_link_all = cp_r.link(kk); end
            if is_protectable && d < rho_prot
                rho_prot = d; cp_link_prot = cp_r.link(kk);
            end
            if kk == k_cp_list(j) && d < rho_tgt, rho_tgt = d; end
        end
    end
    if ~isfinite(rho_prot), rho_prot = rho_all; end
    r.rho_min_qr(k) = rho_prot;
    r.rho_min_qr_whole(k) = rho_all;
    r.rho_min_qr_target(k) = rho_tgt;
    r.cp_link_at_min(k) = cp_link_all;
    r.cp_link_prot_min(k) = cp_link_prot;
    cp_q = K.control_points(q', p, fapf);
    rho_q = inf;
    for kk = 1:size(cp_q.pos,2)
        for j = 1:size(obstacles.pos,2)
            rho_q = min(rho_q, norm(cp_q.pos(:,kk) - obstacles.pos(:,j)));
        end
    end
    r.rho_min_q(k) = rho_q;
    if k < N
        q = q + sim.T_s*q_dot + 0.5*sim.T_s^2*q_ddot;
        q_dot = q_dot + sim.T_s*q_ddot;
    end
end
[~, kmin_prot] = min(r.rho_min_qr);
[~, kmin_whole] = min(r.rho_min_qr_whole);
r.kcrit_link = r.cp_link_prot_min(kmin_prot);
r.kcrit_link_whole = r.cp_link_at_min(kmin_whole);
r.obstacles_pos = obstacles.pos_init + T_end * obstacles.vel;
r.obstacles_pos_init = obstacles.pos_init;
r.obstacles_vel = obstacles.vel;
r.k_cp_list = obstacles.k_cp;
r.N_obs = N_obs;
end

function print_statistical_summary(campaign, P)
d_s = P.fapf.d_s; r_obs = P.fapf.obs_radius; %#ok<NASGU>
N_list = campaign.N_list; n = campaign.n_seeds;
fprintf('\n========================================================================\n');
fprintf('           STATISTICAL SUMMARY - MODE: %s\n', P.fapf.mc_target_mode);
fprintf('========================================================================\n');
fprintf('--- TABLE 1: OUTCOME ---\n');
fprintf('%-3s | %-4s | %-20s | %-5s | %-5s | %-5s\n', 'N','n','OK [%] (95% Wilson)','WARN','FAIL','STRUC');
fprintf('----+------+----------------------+-------+-------+-------\n');
for iN = 1:numel(N_list)
    R = campaign.results{iN};
    k_ok=sum(R.ok); k_wn=sum(R.warn); k_fl=sum(R.fail); k_st=sum(R.fail_structural);
    [lo, hi] = wilson_ci(k_ok, n);
    fprintf('%-3d | %-4d | %5.1f [%5.1f, %5.1f] | %-5d | %-5d | %-5d\n', ...
        R.N, n, 100*k_ok/n, 100*lo, 100*hi, k_wn, k_fl, k_st);
end
fprintf('========================================================================\n');
end

function [lo, hi] = wilson_ci(k, n, z)
if nargin<3, z=1.96; end
if n==0, lo=0; hi=0; return; end
ph=k/n; den=1+z^2/n; c=(ph+z^2/(2*n))/den;
h=(z*sqrt(ph*(1-ph)/n+z^2/(4*n^2)))/den;
lo=max(0,c-h); hi=min(1,c+h);
end
