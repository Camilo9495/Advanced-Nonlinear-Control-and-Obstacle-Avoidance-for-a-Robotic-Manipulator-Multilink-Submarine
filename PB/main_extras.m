% ========================================================================
% MAIN_EXTRAS - Consolidated extra experiments
% -------------------------------------------------------------------------
% MODE selector (change at top):
%   'baselines' : tracker comparison (CTC/BLSMC/STSMC/FSMC-ESO)
%   'noise'     : encoder noise robustness
%   'ablation'  : m_hi / d_s_margin ablation on E4
%   'animate'   : E3 animation (2 moving obstacles)
% ========================================================================
MODE = 'baselines';
% ------------------------------------------------------------------------
clear -except MODE; clc; close all;
C = palette_okabe_ito();
switch lower(MODE)
    case 'baselines', run_baselines_mode(C);
    case 'noise',     run_noise_mode(C);
    case 'ablation',  run_ablation_mode();
    case 'animate',   run_animate_mode();
    otherwise, error('Unknown MODE: %s', MODE);
end

% ========================================================================
function run_baselines_mode(C)
fprintf('========================================\n');
fprintf('   COMPARATIVA DE TRACKERS\n');
fprintf('========================================\n');
trackers = {'ctc','blsmc','stsmc','fsmceso'};
labels   = {'CTC','BLSMC','STSMC','FSMC-ESO'};
nT = numel(trackers);
metrics = struct();
for i = 1:nT
    tn = trackers{i};
    fprintf('\n>>> Tracker: %s\n', labels{i});
    P  = params_fapf_solo();
    K  = kinematics_fapf_solo();
    D  = dynamics_fapf_solo(K);
    TR = tracker_pb_solo(D);
    PL = planner_pb_solo(K, P);
    clear tr_stsmc tr_fsmceso;
    tic;
    r = run_es3_baselines(P, K, D, TR, PL, tn);
    cpu = toc;
    e = r.q_r - r.q;
    rmse = sqrt(mean(e(:).^2));
    rho  = min(r.rho_min_qr);
    tmax = max(abs(r.tau(:)));
    tv_q = sum(sum(abs(diff(r.q, 1, 2))));
    tau_dot = diff(r.tau, 1, 2) / P.sim.T_s;
    hfe  = sqrt(mean(tau_dot(:).^2));
    tol = 1e-6;
    tau_max_m = repmat(P.tracker.tau_max(:), 1, length(r.t));
    sat = 100*sum(abs(r.tau) >= tau_max_m - tol, 'all') / numel(r.tau);
    metrics.(tn).rmse = rmse; metrics.(tn).rho = rho;
    metrics.(tn).tmax = tmax; metrics.(tn).tv_q = tv_q;
    metrics.(tn).hfe = hfe;   metrics.(tn).sat = sat;
    metrics.(tn).cpu = cpu;   metrics.(tn).r = r;
    fprintf('  RMSE = %.4f rad | rho = %.4f m | max|tau| = %.4f N m\n', rmse, rho, tmax);
    fprintf('  TV = %.4f | HFE = %.4e | Sat = %.2f %% | CPU = %.2f s\n', tv_q, hfe, sat, cpu);
end
fprintf('\n========================================\n');
fprintf('   TABLA COMPARATIVA\n');
fprintf('========================================\n');
fprintf('%-10s | %-8s | %-8s | %-9s | %-8s | %-10s | %-7s\n', ...
    'Tracker','RMSE','rho_min','max|tau|','TV(q)','HFE','CPU [s]');
fprintf('-----------|----------|----------|-----------|----------|------------|--------\n');
for i = 1:nT
    tn = trackers{i}; m = metrics.(tn);
    fprintf('%-10s | %8.4f | %8.4f | %9.4f | %8.4f | %10.4e | %7.2f\n', ...
        labels{i}, m.rmse, m.rho, m.tmax, m.tv_q, m.hfe, m.cpu);
end
fprintf('========================================\n');
colores = C.trackers;
set(0,'DefaultAxesFontSize',C.style.fontsize);
set(0,'DefaultTextFontSize',C.style.fontsize);
set(0,'DefaultLineLineWidth',C.style.lw_sec);
set(0,'DefaultAxesFontName',C.style.font);
set(0,'DefaultTextFontName',C.style.font);
set(0,'DefaultAxesTickDir','out');
set(0,'DefaultTextInterpreter','latex');
set(0,'DefaultLegendInterpreter','latex');
set(0,'DefaultAxesTickLabelInterpreter','latex');
P = params_fapf_solo();
figure('Name','BASELINES-1: Metricas','Color','w','Position',[50 50 1400 700]);
ax = subplot(2,3,1); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
rmse_v = zeros(nT,1); rho_v = zeros(nT,1); tmax_v = zeros(nT,1);
tv_v = zeros(nT,1); hfe_v = zeros(nT,1); cpu_v = zeros(nT,1);
for i = 1:nT
    m = metrics.(trackers{i});
    rmse_v(i)=m.rmse; rho_v(i)=m.rho; tmax_v(i)=m.tmax;
    tv_v(i)=m.tv_q; hfe_v(i)=m.hfe; cpu_v(i)=m.cpu;
end
b = bar(ax, rmse_v); set(ax,'XTickLabel',labels);
for i=1:nT, b.FaceColor='flat'; b.CData(i,:)=colores{i}; end
b.EdgeColor = [0.2 0.2 0.2]; ylabel(ax,'RMSE($q$) [rad]');
ax = subplot(2,3,2); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
b = bar(ax, rho_v); set(ax,'XTickLabel',labels);
yline(ax, P.fapf.d_s,':','Color',C.rojo_su,'LineWidth',C.style.lw_main);
for i=1:nT, b.FaceColor='flat'; b.CData(i,:)=colores{i}; end
b.EdgeColor = [0.2 0.2 0.2]; ylabel(ax,'$\min \rho^{qr}$ [m]');
ax = subplot(2,3,3); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
b = bar(ax, tmax_v); set(ax,'XTickLabel',labels);
for i=1:nT, b.FaceColor='flat'; b.CData(i,:)=colores{i}; end
b.EdgeColor = [0.2 0.2 0.2]; ylabel(ax,'$\max|\tau|$ [N$\cdot$m]');
ax = subplot(2,3,4); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
b = bar(ax, tv_v); set(ax,'XTickLabel',labels);
for i=1:nT, b.FaceColor='flat'; b.CData(i,:)=colores{i}; end
b.EdgeColor = [0.2 0.2 0.2]; ylabel(ax,'TV$(q)$ [rad]');
ax = subplot(2,3,5); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
b = bar(ax, hfe_v); set(ax,'XTickLabel',labels);
for i=1:nT, b.FaceColor='flat'; b.CData(i,:)=colores{i}; end
b.EdgeColor = [0.2 0.2 0.2]; ylabel(ax,'HFE');
ax = subplot(2,3,6); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
b = bar(ax, cpu_v); set(ax,'XTickLabel',labels);
for i=1:nT, b.FaceColor='flat'; b.CData(i,:)=colores{i}; end
b.EdgeColor = [0.2 0.2 0.2]; ylabel(ax,'CPU [s]');
figure('Name','BASELINES-2: Trayectorias 3D','Color','w','Position',[100 100 1100 800]);
ax = axes; hold(ax,'on'); grid(ax,'on'); box(ax,'on');
r0 = metrics.ctc.r;
if ~isempty(r0.obstacles_pos)
    o = r0.obstacles_pos(:,end);
    [Xs,Ys,Zs] = sphere(60);
    surf(ax, o(1)+P.fapf.d_s*Xs, o(2)+P.fapf.d_s*Ys, o(3)+P.fapf.d_s*Zs, ...
        'FaceColor',C.rojo_su,'FaceAlpha',0.18,'EdgeColor','none','DisplayName','$d_s$');
    plot3(ax, o(1),o(2),o(3),'s','MarkerSize',14, ...
        'MarkerFaceColor',C.vino,'MarkerEdgeColor','k','DisplayName','Obstaculo');
end
plot3(ax, r0.x_nominal(:,1),r0.x_nominal(:,2),r0.x_nominal(:,3), ...
    '--','Color',C.gris,'LineWidth',3,'DisplayName','Nominal');
for i = 1:nT
    r = metrics.(trackers{i}).r;
    plot3(ax, r.x_modified(:,1),r.x_modified(:,2),r.x_modified(:,3), ...
        'LineWidth',C.style.lw_sec,'Color',colores{i},'DisplayName',labels{i});
end
xlabel(ax,'$X$ [m]'); ylabel(ax,'$Y$ [m]'); zlabel(ax,'$Z$ [m]');
legend(ax,'Location','best','Box','on','Color',[1 1 1 0.85], ...
    'EdgeColor',[0.7 0.7 0.7],'FontSize',C.style.fontsize_sm);
view(ax,45,30); axis(ax,'equal'); rotate3d on;
camlight(ax,'headlight'); lighting(ax,'gouraud');
figure('Name','BASELINES-3: Torques + Error','Color','w','Position',[150 150 1300 800]);
ax = subplot(2,2,1); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
for i = 1:nT
    r = metrics.(trackers{i}).r;
    plot(ax, r.t, vecnorm(r.tau,2,1),'LineWidth',C.style.lw_sec,'Color',colores{i},'DisplayName',labels{i});
end
ylabel(ax,'$\|\tau\|$ [N$\cdot$m]'); xlabel(ax,'$t$ [s]');
legend(ax,'Location','best','Box','on','Color',[1 1 1 0.85],'EdgeColor',[0.7 0.7 0.7],'FontSize',C.style.fontsize_sm);
ax = subplot(2,2,2); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
for i = 1:nT
    r = metrics.(trackers{i}).r;
    plot(ax, r.t, vecnorm(r.tau - metrics.ctc.r.tau, 2, 1), ...
        'LineWidth',C.style.lw_lim,'Color',colores{i},'DisplayName',labels{i});
end
ylabel(ax,'$\|\tau - \tau_{CTC}\|$ [N$\cdot$m]'); xlabel(ax,'$t$ [s]');
legend(ax,'Location','best','Box','on','Color',[1 1 1 0.85],'EdgeColor',[0.7 0.7 0.7],'FontSize',C.style.fontsize_sm);
ax = subplot(2,2,3); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
for i = 1:nT
    r = metrics.(trackers{i}).r;
    plot(ax, r.t, vecnorm(r.q_r - r.q, 2, 1),'LineWidth',C.style.lw_sec, ...
        'Color',colores{i},'DisplayName',labels{i});
end
ylabel(ax,'$\|q_r - q\|$ [rad]'); xlabel(ax,'$t$ [s]');
legend(ax,'Location','best','Box','on','Color',[1 1 1 0.85],'EdgeColor',[0.7 0.7 0.7],'FontSize',C.style.fontsize_sm);
ax = subplot(2,2,4); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
for i = 1:nT
    r = metrics.(trackers{i}).r;
    plot(ax, r.t, r.rho_min_qr,'LineWidth',C.style.lw_sec,'Color',colores{i},'DisplayName',labels{i});
end
yline(ax, P.fapf.d_s,':','Color',C.rojo_su,'LineWidth',C.style.lw_main,'HandleVisibility','off');
ylabel(ax,'$\rho_{\min}^{qr}$ [m]'); xlabel(ax,'$t$ [s]');
legend(ax,'Location','best','Box','on','Color',[1 1 1 0.85],'EdgeColor',[0.7 0.7 0.7],'FontSize',C.style.fontsize_sm);
fprintf('\n[OK] Figuras BASELINES-1..3 generadas.\n');
end

function log_data = run_es3_baselines(P, K, D, TR, PL, tracker_name)
sim = P.sim; p = P.robot; h = P.hydro; b = P.buoy;
fapf = P.fapf; flt = P.filter; tr = P.tracker;
n = p.n;
t = 0:sim.T_s:sim.T_end_fapf; N = length(t);
q = sim.q0(:); q_dot = zeros(n,1);
q_0_all = zeros(n,N);
for k = 1:N
    s = (k-1)/(N-1);
    q_0_all(:,k) = sim.q0(:) + s*(sim.q_goal(:) - sim.q0(:));
end
k_obs = round(0.5*N);
x_path = K.forward(q_0_all(:,k_obs)', p);
obstacles.pos = x_path(:) + [0; 0.30; 0];
obstacles.vel = [0; -0.015; 0];
obstacles.radius = fapf.obs_radius;
log_data = init_logs_baselines(N, n);
fs = struct(); fs.initialized = false;
as = struct(); plan_state = struct();
fis = readfis('compensador_fapf.fis');
alpha_tau = 0.15; tau_filt = zeros(n,1);
trk_fn = TR.(tracker_name);
for k = 1:N
    s = (k-1)/(N-1);
    q_0 = sim.q0(:) + s*(sim.q_goal(:) - sim.q0(:));
    obstacles.pos = obstacles.pos + sim.T_s*obstacles.vel;
    [out, plan_state] = PL.compute_all(q, q_0, obstacles, fis, fapf, P, K, plan_state);
    [~, as] = PL.activation_logic(out.rho_min, as, fapf);
    [q_r, v_r, a_r, fs] = PL.jerk_filter(out.q_r_raw, fs, flt, sim.T_s);
    tau = trk_fn(q, q_dot, q_r, v_r, a_r, p, h, b, tr, D);
    tau = alpha_tau * tau + (1-alpha_tau) * tau_filt;
    tau_filt = tau;
    q_ddot = D.full(q, q_dot, tau, zeros(3,1), p, h, b);
    log_data.t(k)=t(k); log_data.q(:,k)=q;
    log_data.tau(:,k)=tau; log_data.q_r(:,k)=q_r;
    log_data.escape_mag(k) = out.escape_mag;
    log_data.x_nominal(k,:) = K.forward(q_0', p)';
    log_data.x_modified(k,:) = K.forward(q_r', p)';
    cp = K.control_points(q_r', p, fapf);
    rr = inf;
    for kk = 1:size(cp.pos,2)
        for jj = 1:size(obstacles.pos,2)
            rr = min(rr, norm(cp.pos(:,kk) - obstacles.pos(:,jj)));
        end
    end
    log_data.rho_min_qr(k) = rr;
    if k < N
        q = q + sim.T_s*q_dot + 0.5*sim.T_s^2*q_ddot;
        q_dot = q_dot + sim.T_s*q_ddot;
    end
end
log_data.obstacles_pos = obstacles.pos;
end

function log_data = init_logs_baselines(N, n)
log_data.t = zeros(1,N); log_data.q = zeros(n,N);
log_data.tau = zeros(n,N); log_data.q_r = zeros(n,N);
log_data.rho_min_qr = zeros(1,N); log_data.escape_mag = zeros(1,N);
log_data.x_nominal = zeros(N,3); log_data.x_modified = zeros(N,3);
log_data.obstacles_pos = [];
end

% ========================================================================
function run_noise_mode(C)
fprintf('========================================\n');
fprintf('   ROBUSTEZ AL RUIDO DE ENCODER\n');
fprintf('========================================\n');
P  = params_fapf_solo();
K  = kinematics_fapf_solo();
D  = dynamics_fapf_solo(K);
TR = tracker_pb_solo(D);
PL = planner_pb_solo(K, P);
sn.bits = 12;
sn.resolution = 2*pi / (2^sn.bits);
sn.noise_lsb = 3;
sn.alpha_filt = 0.9;
r_no  = run_es3_noise(P, K, D, TR, PL, false, sn);
r_yes = run_es3_noise(P, K, D, TR, PL, true, sn);
e_no = r_no.q_r - r_no.q;
e_yes= r_yes.q_r - r_yes.q;
rmse_no = sqrt(mean(e_no(:).^2));
rmse_yes = sqrt(mean(e_yes(:).^2));
rho_no = min(r_no.rho_min_qr);
rho_yes = min(r_yes.rho_min_qr);
tau_no = max(abs(r_no.tau(:)));
tau_yes = max(abs(r_yes.tau(:)));
esc_no = max(r_no.escape_mag);
esc_yes = max(r_yes.escape_mag);
fprintf('\nRMSE no=%.4f yes=%.4f | rho no=%.4f yes=%.4f\n', ...
    rmse_no, rmse_yes, rho_no, rho_yes);
fprintf('tau no=%.4f yes=%.4f | esc no=%.4f yes=%.4f\n', ...
    tau_no, tau_yes, esc_no, esc_yes);
set(0,'DefaultAxesFontSize',C.style.fontsize);
set(0,'DefaultTextFontSize',C.style.fontsize);
set(0,'DefaultLineLineWidth',C.style.lw_sec);
set(0,'DefaultAxesFontName',C.style.font);
set(0,'DefaultTextFontName',C.style.font);
set(0,'DefaultAxesTickDir','out');
set(0,'DefaultTextInterpreter','latex');
set(0,'DefaultLegendInterpreter','latex');
set(0,'DefaultAxesTickLabelInterpreter','latex');
figure('Name','NOISE-1','Color','w','Position',[50 50 1400 850]);
ax = subplot(3,2,1); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax, r_no.t, r_no.rho_min_qr,'-','Color',C.gris,'LineWidth',C.style.lw_sec,'DisplayName','No noise');
plot(ax, r_yes.t, r_yes.rho_min_qr,'-','Color',C.rojo,'LineWidth',C.style.lw_sec,'DisplayName','With noise');
yline(ax, P.fapf.d_s,':','Color',C.rojo_su,'LineWidth',C.style.lw_lim,'HandleVisibility','off');
xlabel(ax,'$t$ [s]'); ylabel(ax,'$\rho_{\min}^{qr}$ [m]');
legend(ax,'Location','best','Box','on','Color',[1 1 1 0.85],'EdgeColor',[0.7 0.7 0.7],'FontSize',C.style.fontsize_sm);
ax = subplot(3,2,2); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax, r_no.t, vecnorm(r_no.tau,2,1),'-','Color',C.gris,'LineWidth',C.style.lw_sec,'DisplayName','No noise');
plot(ax, r_yes.t, vecnorm(r_yes.tau,2,1),'-','Color',C.rojo,'LineWidth',C.style.lw_sec,'DisplayName','With noise');
xlabel(ax,'$t$ [s]'); ylabel(ax,'$\|\tau\|$ [N$\cdot$m]');
legend(ax,'Location','best','Box','on','Color',[1 1 1 0.85],'EdgeColor',[0.7 0.7 0.7],'FontSize',C.style.fontsize_sm);
ax = subplot(3,2,3); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax, r_no.t, r_no.escape_mag,'-','Color',C.gris,'LineWidth',C.style.lw_sec,'DisplayName','No noise');
plot(ax, r_yes.t, r_yes.escape_mag,'-','Color',C.rojo,'LineWidth',C.style.lw_sec,'DisplayName','With noise');
xlabel(ax,'$t$ [s]'); ylabel(ax,'$|dq_{escape}|$ [rad]');
legend(ax,'Location','best','Box','on','Color',[1 1 1 0.85],'EdgeColor',[0.7 0.7 0.7],'FontSize',C.style.fontsize_sm);
ax = subplot(3,2,4); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
stairs(ax, r_no.t, r_no.escape_active,'-','Color',C.gris,'LineWidth',C.style.lw_sec,'DisplayName','No noise');
stairs(ax, r_yes.t, r_yes.escape_active,'-','Color',C.rojo,'LineWidth',C.style.lw_sec,'DisplayName','With noise');
ylim(ax,[-0.1 1.1]); yticks(ax,[0 1]); yticklabels(ax,{'Inactive','Active'});
xlabel(ax,'$t$ [s]'); ylabel(ax,'Flag');
legend(ax,'Location','best','Box','on','Color',[1 1 1 0.85],'EdgeColor',[0.7 0.7 0.7],'FontSize',C.style.fontsize_sm);
ax = subplot(3,2,5); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
plot(ax, r_no.t, vecnorm(r_no.q_r-r_no.q,2,1),'-','Color',C.gris,'LineWidth',C.style.lw_sec);
plot(ax, r_yes.t, vecnorm(r_yes.q_r-r_yes.q,2,1),'-','Color',C.rojo,'LineWidth',C.style.lw_sec);
xlabel(ax,'$t$ [s]'); ylabel(ax,'$\|q_r-q\|$ [rad]');
ax = subplot(3,2,6); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
N_init = round(0.1 / P.sim.T_s);
noise_raw = r_yes.q_meas(:,1:N_init) - r_yes.q(:,1:N_init);
histogram(ax, noise_raw(:), 40,'FaceColor',C.rojo,'EdgeColor',[0.2 0.2 0.2],'LineWidth',0.5);
xline(ax,  3*sn.resolution,'--','Color',[0.2 0.2 0.2],'LineWidth',C.style.lw_lim);
xline(ax, -3*sn.resolution,'--','Color',[0.2 0.2 0.2],'LineWidth',C.style.lw_lim);
xlabel(ax,'$q_{meas} - q_{true}$ [rad]'); ylabel(ax,'Count');
figure('Name','NOISE-2','Color','w','Position',[100 100 1200 600]);
ax = subplot(1,2,1); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
noise_sim = 3*sn.resolution * (rand(1,10000)-0.5);
histogram(ax, noise_sim, 40,'FaceColor',C.azul,'EdgeColor',[0.2 0.2 0.2],'LineWidth',0.5);
xline(ax,  3*sn.resolution/2,'--','Color',C.rojo,'LineWidth',C.style.lw_main);
xline(ax, -3*sn.resolution/2,'--','Color',C.rojo,'LineWidth',C.style.lw_main);
xlabel(ax,'Encoder error [rad]'); ylabel(ax,'Count');
ax = subplot(1,2,2); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
q_true_sample = linspace(0, pi/4, 200);
q_quant = round(q_true_sample / sn.resolution) * sn.resolution;
plot(ax, q_true_sample, q_quant - q_true_sample,'-','Color',C.azul,'LineWidth',C.style.lw_sec);
xlabel(ax,'$q_{true}$ [rad]'); ylabel(ax,'Quantization error [rad]');
fprintf('\n[OK] NOISE-1 and NOISE-2 figures generated.\n');
end

function log_data = run_es3_noise(P, K, D, TR, PL, use_noise, sn)
sim = P.sim; p = P.robot; h = P.hydro; b = P.buoy;
fapf = P.fapf; flt = P.filter; tr = P.tracker;
n = p.n;
t = 0:sim.T_s:sim.T_end_fapf; N = length(t);
q = sim.q0(:); q_dot = zeros(n,1);
q_0_all = zeros(n,N);
for k = 1:N
    s = (k-1)/(N-1);
    q_0_all(:,k) = sim.q0(:) + s*(sim.q_goal(:) - sim.q0(:));
end
k_obs = round(0.5*N);
x_path = K.forward(q_0_all(:,k_obs)', p);
obstacles.pos = x_path(:) + [0; 0.30; 0];
obstacles.vel = [0; -0.015; 0];
obstacles.radius = fapf.obs_radius;
log_data = init_logs_noise(N, n);
fs = struct(); fs.initialized = false;
as = struct(); plan_state = struct();
fis = readfis('compensador_fapf.fis');
sensor_state.q_filt = q; sensor_state.q_prev = q;
alpha_tau = 0.15; tau_filt = zeros(n,1);
rng(42);
for k = 1:N
    s = (k-1)/(N-1);
    q_0 = sim.q0(:) + s*(sim.q_goal(:) - sim.q0(:));
    obstacles.pos = obstacles.pos + sim.T_s*obstacles.vel;
    if use_noise
        [q_meas, q_dot_meas, sensor_state] = sensor_model_local(q, q_dot, sim.T_s, sn, sensor_state);
    else
        q_meas = q; q_dot_meas = q_dot;
        sensor_state.q_filt = q; sensor_state.q_prev = q;
    end
    [out, plan_state] = PL.compute_all(q_meas, q_0, obstacles, fis, fapf, P, K, plan_state);
    [~, as] = PL.activation_logic(out.rho_min, as, fapf);
    [q_r, v_r, a_r, fs] = PL.jerk_filter(out.q_r_raw, fs, flt, sim.T_s);
    tau = TR.ctc(q_meas, q_dot_meas, q_r, v_r, a_r, p, h, b, tr, D);
    tau = alpha_tau * tau + (1-alpha_tau) * tau_filt;
    tau_filt = tau;
    q_ddot = D.full(q, q_dot, tau, zeros(3,1), p, h, b);
    log_data.t(k)=t(k); log_data.q(:,k)=q;
    log_data.q_dot(:,k)=q_dot; log_data.q_meas(:,k)=q_meas;
    log_data.tau(:,k)=tau; log_data.q_r(:,k)=q_r;
    log_data.escape_mag(k)=out.escape_mag;
    log_data.escape_active(k)=out.escape_active;
    log_data.x_nominal(k,:)=K.forward(q_0', p)';
    log_data.x_modified(k,:)=K.forward(q_r', p)';
    cp = K.control_points(q_r', p, fapf);
    rr = inf;
    for kk = 1:size(cp.pos,2)
        for jj = 1:size(obstacles.pos,2)
            rr = min(rr, norm(cp.pos(:,kk) - obstacles.pos(:,jj)));
        end
    end
    log_data.rho_min_qr(k) = rr;
    if k < N
        q = q + sim.T_s*q_dot + 0.5*sim.T_s^2*q_ddot;
        q_dot = q_dot + sim.T_s*q_ddot;
    end
end
log_data.obstacles_pos = obstacles.pos;
end

function [q_meas, q_dot_meas, state] = sensor_model_local(q_true, q_dot_true, T_s, sn, state)
if ~isfield(state,'q_filt'),     state.q_filt = q_true(:); end
if ~isfield(state,'q_prev'),     state.q_prev = q_true(:); end
if ~isfield(state,'q_dot_filt'), state.q_dot_filt = zeros(size(q_true(:))); end
res = sn.resolution;
q_quant = round(q_true(:) / res) * res;
noise = sn.noise_lsb * res * (rand(size(q_quant)) - 0.5);
q_meas = sn.alpha_filt * state.q_filt + (1 - sn.alpha_filt) * (q_quant + noise);
state.q_filt = q_meas;
q_dot_raw = (q_meas - state.q_prev) / T_s;
alpha_v = 0.02;
state.q_dot_filt = (1 - alpha_v) * state.q_dot_filt + alpha_v * q_dot_raw;
q_dot_meas = state.q_dot_filt;
state.q_prev = q_meas;
end

function log_data = init_logs_noise(N, n)
log_data.t = zeros(1,N); log_data.q = zeros(n,N);
log_data.q_dot = zeros(n,N); log_data.q_meas = zeros(n,N);
log_data.tau = zeros(n,N); log_data.q_r = zeros(n,N);
log_data.rho_min_qr = zeros(1,N);
log_data.escape_mag = zeros(1,N);
log_data.escape_active = zeros(1,N);
log_data.x_nominal = zeros(N,3); log_data.x_modified = zeros(N,3);
log_data.obstacles_pos = [];
end

% ========================================================================
function run_ablation_mode()
USE_CURRENT = false;
fprintf('\n>>> Ablation %s current\n', ternary(USE_CURRENT,'WITH','WITHOUT'));
P  = params_fapf_solo();
K  = kinematics_fapf_solo();
D  = dynamics_fapf_solo(K);
TR = tracker_pb_solo(D);
PL = planner_pb_solo(K, P);
P.sim.use_current_for_ablation = USE_CURRENT;
fprintf('\n--- Ablation 1: escape bound m_hi ---\n');
mhi_list = [0.3 0.5 0.7 1.0 1.6];
abl_mhi = cell(size(mhi_list));
for i = 1:numel(mhi_list)
    Pp = P; Pp.fapf.pl_m_hi = mhi_list(i);
    fprintf('  m_hi = %.1f rad...\n', mhi_list(i));
    abl_mhi{i} = run_e4_closed_loop_local(Pp, K, D, TR, PL);
end
fprintf('\n--- Ablation 2: safety margin d_s_margin ---\n');
m_list = [0.00 0.05 0.10];
abl_m = cell(size(m_list));
for i = 1:numel(m_list)
    Pp = P; Pp.fapf.pl_d_s_margin = m_list(i);
    fprintf('  d_s_margin = %.2f m...\n', m_list(i));
    abl_m{i} = run_e4_closed_loop_local(Pp, K, D, TR, PL);
end
fprintf('\n========================================\n');
fprintf('   ABLATION SUMMARY\n');
fprintf('========================================\n');
fprintf('%-14s | %-10s | %-10s | %-9s | %-9s | %-6s\n', ...
    'Parameter','min rho_qr','min rho_q','L_path','max|tau|','Safety');
fprintf('---------------|------------|------------|-----------|-----------|-------\n');
for i = 1:numel(mhi_list)
    r = abl_mhi{i};
    s = classify_local(min(r.rho_min_q), P.fapf.d_s, P.fapf.obs_radius);
    fprintf('m_hi=%-9.1f | %10.4f | %10.4f | %9.4f | %9.4f | %-6s\n', ...
        mhi_list(i), min(r.rho_min_qr), min(r.rho_min_q), ...
        r.L_path, max(abs(r.tau(:))), s);
end
for i = 1:numel(m_list)
    r = abl_m{i};
    s = classify_local(min(r.rho_min_q), P.fapf.d_s, P.fapf.obs_radius);
    fprintf('margin=%-7.2f | %10.4f | %10.4f | %9.4f | %9.4f | %-6s\n', ...
        m_list(i), min(r.rho_min_qr), min(r.rho_min_q), ...
        r.L_path, max(abs(r.tau(:))), s);
end
fprintf('========================================\n');
fprintf('  d_s = %.2f m, r_obs = %.2f m\n', P.fapf.d_s, P.fapf.obs_radius);
set(0,'DefaultAxesFontSize',11);
set(0,'DefaultLineLineWidth',1.8);
fig = figure('Name','Ablation study','Color','w','Position',[100 100 1400 800]);
X1 = zeros(numel(mhi_list),3);
for i = 1:numel(mhi_list)
    r = abl_mhi{i};
    X1(i,1) = min(r.rho_min_q);
    X1(i,2) = r.L_path;
    X1(i,3) = max(abs(r.tau(:)));
end
subplot(2,3,1); hold on; grid on; box on;
plot(mhi_list, X1(:,1),'bo-','LineWidth',2,'MarkerSize',10,'MarkerFaceColor','b');
yline(P.fapf.d_s,'r--','LineWidth',2);
xlabel('$m_{\mathrm{hi}}$ [rad]','Interpreter','latex');
ylabel('$\min \rho_{\min}^{q}$ [m]','Interpreter','latex');
subplot(2,3,2); hold on; grid on; box on;
plot(mhi_list, X1(:,2),'ms-','LineWidth',2,'MarkerSize',10,'MarkerFaceColor','m');
xlabel('$m_{\mathrm{hi}}$ [rad]','Interpreter','latex');
ylabel('$L_{\mathrm{path}}$ [m]','Interpreter','latex');
subplot(2,3,3); hold on; grid on; box on;
plot(mhi_list, X1(:,3),'rs-','LineWidth',2,'MarkerSize',10,'MarkerFaceColor','r');
xlabel('$m_{\mathrm{hi}}$ [rad]','Interpreter','latex');
ylabel('$\max |\tau|$ [$\mathrm{N\cdot m}$]','Interpreter','latex');
X2 = zeros(numel(m_list),3);
for i = 1:numel(m_list)
    r = abl_m{i};
    X2(i,1) = min(r.rho_min_q);
    X2(i,2) = r.L_path;
    X2(i,3) = max(abs(r.tau(:)));
end
subplot(2,3,4); hold on; grid on; box on;
plot(m_list, X2(:,1),'bo-','LineWidth',2,'MarkerSize',10,'MarkerFaceColor','b');
yline(P.fapf.d_s,'r--','LineWidth',2);
xlabel('$\Delta_{\mathrm{margin}}$ [m]','Interpreter','latex');
ylabel('$\min \rho_{\min}^{q}$ [m]','Interpreter','latex');
subplot(2,3,5); hold on; grid on; box on;
plot(m_list, X2(:,2),'ms-','LineWidth',2,'MarkerSize',10,'MarkerFaceColor','m');
xlabel('$\Delta_{\mathrm{margin}}$ [m]','Interpreter','latex');
ylabel('$L_{\mathrm{path}}$ [m]','Interpreter','latex');
subplot(2,3,6); hold on; grid on; box on;
plot(m_list, X2(:,3),'rs-','LineWidth',2,'MarkerSize',10,'MarkerFaceColor','r');
xlabel('$\Delta_{\mathrm{margin}}$ [m]','Interpreter','latex');
ylabel('$\max |\tau|$ [$\mathrm{N\cdot m}$]','Interpreter','latex');
save_fig_pdf(fig,'results_ablation_e4');
fprintf('\n[OK] Figure saved as results_ablation_e4.pdf\n');
end

function r = run_e4_closed_loop_local(P, K, D, TR, PL)
sim = P.sim; p = P.robot; h = P.hydro; b = P.buoy;
fapf = P.fapf; flt = P.filter; tr = P.tracker;
n = p.n;
t = 0:sim.T_s:sim.T_end_fapf; N = length(t);
q = sim.q0(:); q_dot = zeros(n,1);
q_0_all = zeros(n,N);
for k = 1:N
    s = (k-1)/(N-1);
    q_0_all(:,k) = sim.q0(:) + s*(sim.q_goal(:) - sim.q0(:));
end
k1 = round(0.4*N); k2 = round(0.6*N);
x1 = K.forward(q_0_all(:,k1)', p);
x2 = K.forward(q_0_all(:,k2)', p);
obstacles.pos = [x1(:) + [0; 0.20; 0], x2(:) + [0; -0.20; 0]];
obstacles.vel = [-0.0075 0.0075; 0 0; 0 0];
obstacles.radius = fapf.obs_radius * ones(1,2);
use_curr = P.sim.use_current_for_ablation;
t_start = 14.0; t_end = 15.0;
v_current_mag = [0; 1.0; -1.0];
rho_qr = zeros(1,N); rho_q = zeros(1,N);
tau = zeros(n,N); x_mod = zeros(N,3);
fs = struct(); fs.initialized = false;
as = struct(); plan_state = struct();
fis = readfis('compensador_fapf.fis');
alpha_tau = 0.15; tau_filt = zeros(n,1);
for k = 1:N
    s = (k-1)/(N-1);
    q_0 = sim.q0(:) + s*(sim.q_goal(:) - sim.q0(:));
    obstacles.pos = obstacles.pos + sim.T_s*obstacles.vel;
    if use_curr && t(k) >= t_start && t(k) <= t_end
        v_current = v_current_mag;
    else
        v_current = zeros(3,1);
    end
    [out, plan_state] = PL.compute_all(q, q_0, obstacles, fis, fapf, P, K, plan_state);
    rho_min = out.rho_min;
    [~, as] = PL.activation_logic(rho_min, as, fapf);
    [q_r, v_r, a_r, fs] = PL.jerk_filter(out.q_r_raw, fs, flt, sim.T_s);
    tau_k = TR.ctc(q, q_dot, q_r, v_r, a_r, p, h, b, tr, D);
    tau_k = alpha_tau * tau_k + (1-alpha_tau) * tau_filt;
    tau_filt = tau_k;
    q_ddot = D.full(q, q_dot, tau_k, v_current, p, h, b);
    rho_qr(k) = out.rho_min_qr;
    tau(:,k) = tau_k;
    x_mod(k,:) = K.forward(q_r', p)';
    cp_actual = K.control_points(q', p, fapf);
    rq = inf;
    for kk = 1:size(cp_actual.pos,2)
        for jj = 1:size(obstacles.pos,2)
            rq = min(rq, norm(cp_actual.pos(:,kk) - obstacles.pos(:,jj)));
        end
    end
    rho_q(k) = rq;
    if k < N
        q = q + sim.T_s*q_dot + 0.5*sim.T_s^2*q_ddot;
        q_dot = q_dot + sim.T_s*q_ddot;
    end
end
r.t = t; r.rho_min_qr = rho_qr; r.rho_min_q = rho_q;
r.tau = tau; r.x_modified = x_mod;
r.L_path = sum(vecnorm(diff(x_mod,1,1), 2, 2));
end

function s = classify_local(rho, d_s, r_obs)
if rho > d_s, s = 'OK';
elseif rho > r_obs, s = 'WARN';
else, s = 'FAIL'; end
end

function out = ternary(cond, a, b)
if cond, out = a; else, out = b; end
end

% ========================================================================
function run_animate_mode()
P  = params_fapf_solo();
K  = kinematics_fapf_solo();
D  = dynamics_fapf_solo(K);
TR = tracker_pb_solo(D);
PL = planner_pb_solo(K, P);
p = P.robot; h = P.hydro; b = P.buoy;
fapf = P.fapf; flt = P.filter; tr = P.tracker;
sim = P.sim;
n = p.n;
fprintf('=== ANIMACION: E3 (dos obstaculos moviles) ===\n');
T_s = sim.T_s;
T_end = 20;
N = round(T_end/T_s);
t = (0:N-1)*T_s;
q = sim.q0(:);
q_dot = zeros(n,1);
q_0_all = zeros(n, N);
for k = 1:N
    s = (k-1)/(N-1);
    q_0_all(:,k) = sim.q0(:) + s*(sim.q_goal(:) - sim.q0(:));
end
k1 = round(0.40*N); k2 = round(0.60*N);
x1 = K.forward(q_0_all(:,k1)', p);
x2 = K.forward(q_0_all(:,k2)', p);
t1 = (k1-1)*T_s; t2 = (k2-1)*T_s;
v_mag = 0.010;
v1 = [-v_mag; 0; 0];
v2 = [ v_mag; 0; 0];
eps_off = 0.02;
pos1_init = x1(:) + [0;  eps_off; 0] - v1 * t1;
pos2_init = x2(:) + [0; -eps_off; 0] - v2 * t2;
obstacles.pos = [pos1_init, pos2_init];
obstacles.vel = [v1, v2];
obstacles.radius = fapf.obs_radius * ones(1,2);
fprintf('Obstaculo 1: pos = [%.3f, %.3f, %.3f], vel = [%.4f, 0, 0]\n', pos1_init, v1(1));
fprintf('Obstaculo 2: pos = [%.3f, %.3f, %.3f], vel = [%.4f, 0, 0]\n', pos2_init, v2(1));
fprintf('Colisiones garantizadas en t = %.2f s y t = %.2f s\n\n', t1, t2);
fis = readfis('compensador_fapf.fis');
alpha_tau = 0.15; tau_filt = zeros(n,1);
fs = struct(); fs.initialized = false;
as = struct(); plan_state = struct();
x_traj = zeros(N,3); rho_log = zeros(1,N); flag_log = zeros(1,N); tau_log = zeros(n,N);
fig = figure('Name','E3: Dos obstaculos moviles','Color','w','Position',[50 50 1200 850]);
hold on; grid on; box on;
view(45, 25); axis equal; rotate3d on;
ax_range = 1.2;
xlim([-ax_range, ax_range]); ylim([-ax_range, ax_range]); zlim([-0.1, 1.3]);
xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
[Xs, Ys, Zs] = sphere(30);
h_rho0 = gobjects(1,2); h_ds = gobjects(1,2); h_obs = gobjects(1,2);
for j = 1:2
    o = obstacles.pos(:,j);
    h_rho0(j) = surf(o(1)+fapf.rho_0*Xs, o(2)+fapf.rho_0*Ys, o(3)+fapf.rho_0*Zs, ...
        'FaceAlpha',0.05,'EdgeColor','none','FaceColor','m');
    h_ds(j) = surf(o(1)+fapf.d_s*Xs, o(2)+fapf.d_s*Ys, o(3)+fapf.d_s*Zs, ...
        'FaceAlpha',0.15,'EdgeColor',[0.8 0 0],'LineWidth',0.4,'FaceColor','r');
    h_obs(j) = surf(o(1)+fapf.obs_radius*Xs, o(2)+fapf.obs_radius*Ys, o(3)+fapf.obs_radius*Zs, ...
        'FaceAlpha',1.0,'EdgeColor','k','LineWidth',0.3,'FaceColor',[0.6 0 0]);
end
arrow_len = 0.25;
h_arrow = gobjects(1,2);
for j = 1:2
    o = obstacles.pos(:,j);
    u = obstacles.vel(:,j) / norm(obstacles.vel(:,j));
    h_arrow(j) = quiver3(o(1), o(2), o(3), ...
        arrow_len*u(1), arrow_len*u(2), arrow_len*u(3), 0, ...
        'Color',[0.13 0.55 0.13],'LineWidth',2.0,'MaxHeadSize',0.5);
end
x_nom_all = zeros(N,3);
for k = 1:N
    x_nom_all(k,:) = K.forward(q_0_all(:,k)', p)';
end
plot3(x_nom_all(:,1), x_nom_all(:,2), x_nom_all(:,3), ...
    'k--', 'LineWidth', 1.5, 'DisplayName', 'Nominal');
h_robot  = plot3([0 0],[0 0],[0 0], 'b-', 'LineWidth', 4, 'DisplayName','Robot');
h_joints = plot3(0,0,0, 'ko', 'MarkerSize', 8, 'MarkerFaceColor', 'y', 'HandleVisibility','off');
h_ee     = plot3(0,0,0, 'ro', 'MarkerSize', 14, 'MarkerFaceColor', 'r', 'HandleVisibility','off');
h_traj   = plot3(0,0,0, 'b-', 'LineWidth', 1.5, 'DisplayName','Efector');
h_title  = title('t = 0.00 s');
legend('Location','best','FontSize',8);
anim_step = 40;
delay = 0.005;
for k = 1:N
    q_0 = q_0_all(:,k);
    obstacles.pos = obstacles.pos + T_s * obstacles.vel;
    [out, plan_state] = PL.compute_all(q, q_0, obstacles, fis, fapf, P, K, plan_state);
    rho_min = out.rho_min;
    [flag, as] = PL.activation_logic(rho_min, as, fapf);
    [q_r, v_r, a_r, fs] = PL.jerk_filter(out.q_r_raw, fs, flt, T_s);
    q_r = max(flt.q_min(:), min(flt.q_max(:), q_r));
    v_r = max(-flt.dq_max, min(flt.dq_max, v_r));
    a_r = max(-flt.ddq_max, min(flt.ddq_max, a_r));
    tau = TR.ctc(q, q_dot, q_r, v_r, a_r, p, h, b, tr, D);
    tau = alpha_tau*tau + (1-alpha_tau)*tau_filt;
    tau_filt = tau;
    q_ddot = D.full(q, q_dot, tau, zeros(3,1), p, h, b);
    [~, x_all] = K.forward(q', p);
    x_traj(k,:) = x_all(:,end)';
    rho_log(k) = rho_min;
    flag_log(k) = flag;
    tau_log(:,k) = tau;
    if k < N
        q     = q     + T_s*q_dot + 0.5*T_s^2*q_ddot;
        q_dot = q_dot + T_s*q_ddot;
    end
    if mod(k, anim_step) == 0
        set(h_robot, 'XData', x_all(1,:), 'YData', x_all(2,:), 'ZData', x_all(3,:));
        set(h_joints, 'XData', x_all(1,2:end-1), 'YData', x_all(2,2:end-1), ...
                      'ZData', x_all(3,2:end-1));
        set(h_ee, 'XData', x_all(1,end), 'YData', x_all(2,end), 'ZData', x_all(3,end));
        set(h_traj, 'XData', x_traj(1:k,1), 'YData', x_traj(1:k,2), ...
                    'ZData', x_traj(1:k,3));
        for j = 1:2
            o = obstacles.pos(:,j);
            set(h_rho0(j), 'XData', o(1)+fapf.rho_0*Xs, ...
                           'YData', o(2)+fapf.rho_0*Ys, ...
                           'ZData', o(3)+fapf.rho_0*Zs);
            set(h_ds(j),   'XData', o(1)+fapf.d_s*Xs, ...
                           'YData', o(2)+fapf.d_s*Ys, ...
                           'ZData', o(3)+fapf.d_s*Zs);
            set(h_obs(j),  'XData', o(1)+fapf.obs_radius*Xs, ...
                           'YData', o(2)+fapf.obs_radius*Ys, ...
                           'ZData', o(3)+fapf.obs_radius*Zs);
            u = obstacles.vel(:,j) / norm(obstacles.vel(:,j));
            set(h_arrow(j), 'XData', o(1), 'YData', o(2), 'ZData', o(3), ...
                'UData', arrow_len*u(1), 'VData', arrow_len*u(2), ...
                'WData', arrow_len*u(3));
        end
        set(h_title, 'String', sprintf( ...
            'E3 DOS OBSTACULOS | t = %.2f s | \\rho_{min} = %.3f m | flag = %d', ...
            t(k), rho_min, flag));
        drawnow limitrate;
        pause(delay);
    end
end
fprintf('\n=== SIMULACION COMPLETADA ===\n');
fprintf('min(rho_min) = %.4f m  (d_s = %.4f m)\n', min(rho_log), fapf.d_s);
fprintf('max(|tau|)   = %.4f N.m\n', max(abs(tau_log(:))));
if min(rho_log) > fapf.d_s
    fprintf('  SIN COLISION (con PB)\n');
else
    fprintf('  COLISION (rho_min < d_s)\n');
end
fprintf('\n=== VERIFICACION: Colision en la trayectoria nominal ===\n');
rho_nom_log = zeros(1,N);
for k = 1:N
    obstacles_pos_k1 = pos1_init + v1 * t(k);
    obstacles_pos_k2 = pos2_init + v2 * t(k);
    obs_tmp.pos = [obstacles_pos_k1, obstacles_pos_k2];
    cp = K.control_points(q_0_all(:,k)', p, fapf);
    rr = inf;
    for kk = 1:size(cp.pos,2)
        for jj = 1:2
            rr = min(rr, norm(cp.pos(:,kk) - obs_tmp.pos(:,jj)));
        end
    end
    rho_nom_log(k) = rr;
end
[min_rho_nom, k_worst] = min(rho_nom_log);
fprintf('min(rho_nom) = %.4f m en t = %.2f s\n', min_rho_nom, t(k_worst));
if min_rho_nom < fapf.obs_radius
    fprintf('  COLISION FISICA en la nominal (rho_nom < r_obs = %.2f m)\n', fapf.obs_radius);
elseif min_rho_nom < fapf.d_s
    fprintf('  Violacion de seguridad en la nominal (rho_nom < d_s = %.2f m)\n', fapf.d_s);
else
    fprintf('  La nominal es segura (caso no valido para este escenario)\n');
end
end
